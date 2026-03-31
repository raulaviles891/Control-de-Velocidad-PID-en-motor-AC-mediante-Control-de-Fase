// ===================== PINES =====================
#define TRIAC_PIN   5
#define ZC_PIN      2
#define SENSOR_PIN  15

// ===================== TIMER =====================
hw_timer_t *timer = NULL;
volatile int delay_us = 4000;   // Retardo inicial en microsegundos

// ===================== MEDICION =====================
volatile int pulsos = 0;
unsigned long tiempoAnterior = 0;

// ===================== PID =====================
double setpoint = 0;
double pidOutput = 0;
double outVal = 30;

double Kp = 0.071, Ki = 0.0168, Kd = 0.0121;
double error = 0, lastError = 0, integral = 0;

// ===================== INTERRUPCIONES =====================

// Conteo de pulsos (encoder)
void IRAM_ATTR contarPulsos() {
  pulsos++;
}

// Disparo del TRIAC
void IRAM_ATTR onTimer() {
  digitalWrite(TRIAC_PIN, HIGH);
  delayMicroseconds(20);   // Pulso de disparo
  digitalWrite(TRIAC_PIN, LOW);
}

// Cruce por cero
void IRAM_ATTR zeroCrossISR() {
  timerWrite(timer, 0);
  timerAlarm(timer, delay_us, false, 0);  // Nuevo API
}

// ===================== PID =====================
double computePID(double input) {
  error = setpoint - input;

  integral += error;
  integral = constrain(integral, -500, 500);  // Anti-windup

  double derivative = error - lastError;
  lastError = error;

  return (Kp * error) + (Ki * integral) + (Kd * derivative);
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);

  pinMode(TRIAC_PIN, OUTPUT);
  pinMode(ZC_PIN, INPUT);
  pinMode(SENSOR_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(ZC_PIN), zeroCrossISR, RISING);
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), contarPulsos, RISING);

  // Timer a 1 MHz (1 tick = 1 µs)
  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);

  Serial.println("=== Control PID Motor AC sin libreria ===");
  Serial.println("Ingrese setpoint (pulsos/segundo):");
}

// ===================== LOOP =====================
void loop() {
  static String inputString = "";

  // -------- Leer setpoint por Serial --------
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      int sp = inputString.toInt();

      if (sp > 0) {
        setpoint = sp;
        integral = 0;
        pidOutput = 0;

        Serial.print("Nuevo setpoint: ");
        Serial.println(setpoint);
      }

      inputString = "";
    } 
    else if (isDigit(c)) {
      inputString += c;
    }
  }

  // -------- Control cada 1 segundo --------
  if (millis() - tiempoAnterior >= 1000) {

    noInterrupts();
    int pps = pulsos;
    pulsos = 0;
    interrupts();

    if (setpoint > 0) {

      double pidCalc = computePID(pps);

      pidOutput += pidCalc;
      pidOutput = constrain(pidOutput, 0, 50);

      outVal = 30 + pidOutput;
      outVal = constrain(outVal, 30, 80);

      // Convertir potencia (%) → delay (µs)
      delay_us = (int)((1.0 - (outVal / 100.0)) * 8333.0);
      delay_us = constrain(delay_us, 200, 8000);
    }

    // -------- Debug --------
    Serial.print("SP: ");
    Serial.print(setpoint);
    Serial.print(" | PPS: ");
    Serial.print(pps);
    Serial.print(" | Potencia: ");
    Serial.print(outVal);
    Serial.print("% | Delay: ");
    Serial.print(delay_us);
    Serial.println(" us");

    tiempoAnterior = millis();
  }

  delay(20);
}
