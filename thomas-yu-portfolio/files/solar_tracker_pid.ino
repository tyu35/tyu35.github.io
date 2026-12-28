/* Single-axis solar tracker: PID controller
   EE5513, Cal Poly SLO. Ivan Nieto and Thomas Yu.
   Revised December 2026. Checked in simulation only, never on hardware.

   Input:   sensor voltage difference [V], proportional to panel - sun
   Output:  u, the level shifter voltage before the -4 V/V amplifier */

// ---------------- Pins ----------------
const int eastPanel = A0;
const int westPanel = A1;
const int motorPin = 3;       // Timer2 PWM, 490 Hz
const int limitSwitch = 7;

// ---------------- Timing and day/night logic ----------------
const float dt = 0.01f;       // control period [s], set by Timer1
const int STOP = 127;         // 50% duty -> 2.5 V -> 0 V at the motor
const int DRIVE_EAST = 255;   // +18 V at the motor
const int darkThreshold = 20;   // sum of both ADC readings [counts]
const int lightThreshold = 40;
const int dwellSamples = 500;   // 5 s at 10 ms

// ---------------- Scaling between counts and volts ----------------
const float ADC_VOLTS = 1.1f / 1024.0f;  // INTERNAL reference, 10-bit ADC
const float U_MAX = 4.5f;                // level shifter output limit [V]

enum State { TRACKING, RETURNING, PARKED };
State state = TRACKING;
int resetCount = 0;
int startCount = 0;
volatile bool runControlLoop = false;

float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

// Level shifter: u = 1.8*(2.5 - Vavg). Motor: Vm = -4*u.
// Solve for the PWM count that produces the requested u.
int voltsToPwm(float u) {
  float vavg = 2.5f - clampf(u, -U_MAX, U_MAX) / 1.8f;
  return (int)(vavg * 255.0f / 5.0f + 0.5f);
}

// ---------------- Gains [V per V], as used in the simulated controller ----------------
const float Kp = 242.10f;
const float Ki = 114.95f;
const float Kd = 84.84f;
const float Nf = 974.4f;   // derivative filter [rad/s]

float integral = 0.0f;
float derivative = 0.0f;
float prevError = 0.0f;

float computeControl(int east, int west) {
  // East panel shaded -> positive error
  float error = (west - east) * ADC_VOLTS;

  // Trapezoidal integral with clamping, and bilinear filtered derivative
  integral = clampf(integral + 0.5f * Ki * dt * (error + prevError), -U_MAX, U_MAX);
  derivative = ((1.0f - 0.5f * Nf * dt) * derivative + Kd * Nf * (error - prevError))
               / (1.0f + 0.5f * Nf * dt);
  prevError = error;
  return Kp * error + integral + derivative;
}

void resetController() {
  integral = 0.0f;
  derivative = 0.0f;
  prevError = 0.0f;
}

void returnToStart() {
  if (digitalRead(limitSwitch) == LOW) {
    analogWrite(motorPin, STOP);
    state = PARKED;
  } else {
    analogWrite(motorPin, DRIVE_EAST);
  }
}

void setup() {
  pinMode(limitSwitch, INPUT_PULLUP);
  pinMode(motorPin, OUTPUT);
  analogWrite(motorPin, STOP);
  analogReference(INTERNAL);   // 1.1 V bandgap; without this the ADC uses 5 V

  noInterrupts();
  TCCR1A = 0x00;
  TCCR1B = 0x00;
  TCNT1 = 0;
  OCR1A = 625;                 // 10 ms at 16 MHz / 256
  bitSet(TIMSK1, OCIE1A);
  TCCR1B |= bit(CS12);         // prescaler 256
  interrupts();
}

ISR(TIMER1_COMPA_vect) {
  TCNT1 = 0;
  runControlLoop = true;
}

void loop() {
  if (!runControlLoop) return;
  runControlLoop = false;

  int east = analogRead(eastPanel);
  int west = analogRead(westPanel);

  switch (state) {
    case TRACKING:
      resetCount = (east + west < darkThreshold) ? resetCount + 1 : 0;
      if (resetCount >= dwellSamples) {
        state = RETURNING;
        resetCount = 0;
        resetController();
      } else {
        analogWrite(motorPin, voltsToPwm(computeControl(east, west)));
      }
      break;

    case RETURNING:
      returnToStart();
      break;

    case PARKED:
      startCount = (east + west > lightThreshold) ? startCount + 1 : 0;
      if (startCount >= dwellSamples) {
        state = TRACKING;
        startCount = 0;
      }
      break;
  }
}
