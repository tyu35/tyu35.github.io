/* Single-axis solar tracker: full state feedback with observer
   EE5513, Cal Poly SLO. Ivan Nieto and Thomas Yu.
   Revised December 2026. Checked in simulation only, never on hardware.

   States:  xhat = { angle error e [rad], error rate edot [rad/s] },  e = panel - sun
   Output:  u = -K*xhat, the level shifter voltage before the -4 V/V amplifier */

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

// ---------------- Discrete plant (Ts = 10 ms), gains from MATLAB place() ----------------
const float A[2][2] = {{1.0f, 0.00999432f}, {0.0f, 0.99886564f}};
const float B[2] = {-4.575e-6f, -9.148e-4f};  // from u to {e, edot}
const float C = 0.1472f;                      // sensor gain [V/rad]
const float K[2] = {-2186.2f, -479.7f};       // closed-loop poles 0.6, 0.95
const float L[2] = {11.473f, 483.2f};         // observer gain

float xhat[2] = {0.0f, 0.0f};

float computeControl(int east, int west) {
  // East panel shaded -> positive error
  float y = (west - east) * ADC_VOLTS;

  // Control law, saturated exactly as the hardware saturates it
  float u = clampf(-(K[0] * xhat[0] + K[1] * xhat[1]), -U_MAX, U_MAX);

  // Observer: xhat+ = A*xhat + B*u + L*(y - C*xhat)
  float innov = y - C * xhat[0];
  float x0 = A[0][0] * xhat[0] + A[0][1] * xhat[1] + B[0] * u + L[0] * innov;
  float x1 = A[1][0] * xhat[0] + A[1][1] * xhat[1] + B[1] * u + L[1] * innov;
  xhat[0] = x0;
  xhat[1] = x1;
  return u;
}

void resetController() {
  xhat[0] = 0.0f;
  xhat[1] = 0.0f;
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
