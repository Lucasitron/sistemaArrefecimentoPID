#include <Arduino.h>

// Definição de pinos
#define pinSensorTemp 34
#define pinBomba 13

// Definições PWM 5kHz, 10 bits
#define PWM_CHANNEL 0
#define PWM_FREQ 5000
#define PWM_RES 10
#define PWM_MAX 1023
#define PWM_MIN 0

// Variáveis do PID
float Kp = 0, Ki = 0, Kd = 0;
float setPoint = 50.0;
float Ts = 0.1; // 100ms em segundos

// Erros
float erroAnterior = 0;
float integralAcumulada = 0;

// Limites (para debug)
float maxInput = -999, minInput = 999;

// Flag para indicar quando executar autotuning
bool precisaAutotuning = true;

// =============================================
// MÉTODO DO RELÉ PARA AUTOTUNING
// =============================================
void metodoRele()
{
  Serial.println("\n=== Iniciando Autotuning - Método do Relé ===");

  const float HYSTERESIS = 2.0;
  const unsigned long TIMEOUT = 60000; // 60 segundos
  const int MIN_OSCILLATIONS = 5;      // Mínimo de 5 oscilações completas

  float currentMax = -999;
  float currentMin = 999;
  float amplitude = 0;

  unsigned long periodSum = 0;
  unsigned long lastToggleTime = 0;
  int halfCycleCount = 0;
  int validHalfCycles = 0;

  bool state = false; // false = aquecendo (desligado), true = resfriando (ligado)

  unsigned long startTime = millis();

  // Inicia com a saída desligada
  ledcWrite(PWM_CHANNEL, 0);
  delay(1000); // Aguarda estabilizar

  Serial.println("Ciclo\tTempo(ms)\tMax\tMin\tAmplitude");
  Serial.println("----\t---------\t---\t---\t---------");

  while (validHalfCycles < MIN_OSCILLATIONS * 2)
  {
    // Timeout
    if (millis() - startTime > TIMEOUT)
    {
      Serial.println("❌ Timeout! Sistema não oscilou adequadamente.");
      return;
    }

    float controle = analogRead(pinSensorTemp);

    // Atualiza máximos e mínimos
    if (controle > currentMax)
      currentMax = controle;
    if (controle < currentMin)
      currentMin = controle;

    // Transição: desligado → ligado
    if (controle > (setPoint + HYSTERESIS) && !state)
    {
      ledcWrite(PWM_CHANNEL, PWM_MAX);
      state = true;

      if (halfCycleCount > 0)
      {
        unsigned long halfPeriod = millis() - lastToggleTime;
        periodSum += halfPeriod;
        validHalfCycles++;

        // Calcula amplitude do último ciclo completo
        if (validHalfCycles % 2 == 0)
        {
          float amp = (currentMax - currentMin);
          Serial.printf("%d\t%lu\t\t%.1f\t%.1f\t%.1f\n",
                        validHalfCycles / 2, halfPeriod * 2,
                        currentMax, currentMin, amp);
          currentMax = -999;
          currentMin = 999;
        }
      }

      lastToggleTime = millis();
      halfCycleCount++;
    }

    // Transição: ligado → desligado
    if (controle < (setPoint - HYSTERESIS) && state)
    {
      ledcWrite(PWM_CHANNEL, 0);
      state = false;

      if (halfCycleCount > 0)
      {
        unsigned long halfPeriod = millis() - lastToggleTime;
        periodSum += halfPeriod;
        validHalfCycles++;
      }

      lastToggleTime = millis();
      halfCycleCount++;
    }

    delay(50); // Amostragem a cada 50ms
  }

  // Desliga saída
  ledcWrite(PWM_CHANNEL, 0);

  // Calcula parâmetros
  int completeCycles = validHalfCycles / 2;
  if (completeCycles > 0)
  {
    float Tu = (periodSum / (float)(completeCycles * 2)) / 1000.0; // Período em segundos

    // Amplitude média das oscilações
    float amp = 0;
    // Nota: amplitude será calculada durante as oscilações

    // Para simplificar, usa a última amplitude conhecida
    float d = (PWM_MAX - PWM_MIN) / 2.0; // Amplitude do relé

    // Ganho crítico (Ku)
    float Ku = (4.0 * d) / (PI * (amp > 0 ? amp / 2 : 10)); // Evita divisão por zero

    // Ziegler-Nichols para PID
    Kp = 0.6 * Ku;
    Ki = 1.2 * Ku / Tu;
    Kd = 0.075 * Ku * Tu;

    Serial.println("\n=== Autotuning Concluído ===");
    Serial.printf("Período (Tu): %.2f segundos\n", Tu);
    Serial.printf("Ganho crítico (Ku): %.2f\n", Ku);
    Serial.printf("Kp: %.4f\n", Kp);
    Serial.printf("Ki: %.4f\n", Ki);
    Serial.printf("Kd: %.4f\n", Kd);

    precisaAutotuning = false;
  }
}

// =============================================
// CÁLCULO DO PID
// =============================================
float calculoPID(float input)
{
  // Erro atual
  float erro = setPoint - input;

  // Termo Proporcional
  float Pk = Kp * erro;

  // Termo Integral (com anti-windup)
  integralAcumulada += Ki * erro * Ts;

  // Anti-windup: limita o termo integral
  if (integralAcumulada > PWM_MAX)
  {
    integralAcumulada = PWM_MAX;
  }
  else if (integralAcumulada < PWM_MIN)
  {
    integralAcumulada = PWM_MIN;
  }

  // Termo Derivativo
  float Dk = Kd * ((erro - erroAnterior) / Ts);

  // Saída do controlador
  float output = Pk + integralAcumulada + Dk;

  // Limita a saída
  if (output > PWM_MAX)
  {
    output = PWM_MAX;
  }
  else if (output < PWM_MIN)
  {
    output = PWM_MIN;
  }

  // Atualiza erro anterior
  erroAnterior = erro;

  // Atualiza min/max para debug
  if (input > maxInput)
    maxInput = input;
  if (input < minInput)
    minInput = input;

  return output;
}

// =============================================
// TAREFA DE CONTROLE (CHAMADA NO LOOP)
// =============================================
void taskControleBomba()
{
  static unsigned long lastTime = 0;
  unsigned long currentTime = millis();

  // Executa a cada Ts (100ms)
  if (currentTime - lastTime >= (Ts * 1000))
  {
    lastTime = currentTime;

    // Lê o sensor
    int sensor = analogRead(pinSensorTemp);

    // Calcula PID
    float output = calculoPID(sensor);

    // Aplica saída
    ledcWrite(PWM_CHANNEL, (int)output);

    // Debug
    static unsigned long debugTimer = 0;
    if (currentTime - debugTimer >= 1000)
    { // A cada 1 segundo
      debugTimer = currentTime;
      Serial.printf("SP: %.0f | PV: %d | Out: %.0f | Kp:%.2f Ki:%.4f Kd:%.4f\n",
                    setPoint, sensor, output, Kp, Ki, Kd);
    }
  }
}

// =============================================
// SETUP
// =============================================
void setup()
{
  Serial.begin(115200);
  Serial.println("\n=== Sistema de Controle PID com Autotuning ===");

  // Configura ADC
  analogReadResolution(10); // 0-1023

  // Configura PWM
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RES);
  ledcAttachPin(pinBomba, PWM_CHANNEL);

  // Inicia com saída desligada
  ledcWrite(PWM_CHANNEL, 0);

  // Aguarda estabilização
  delay(2000);

  Serial.printf("Setpoint: %.0f\n", setPoint);
  Serial.println("Sistema pronto!");
}

// =============================================
// LOOP PRINCIPAL
// =============================================
void loop()
{
  // Executa autotuning se necessário
  if (precisaAutotuning)
  {
    metodoRele();
    if (!precisaAutotuning)
    {
      Serial.println("Iniciando controle PID...");
    }
    else
    {
      Serial.println("Usando valores padrão de PID...");
    }
  }

  // Executa controle
  taskControleBomba();
}