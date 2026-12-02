// 5-DOF arm driver for Arduino Mega + PCA9685 16-channel PWM board (I2C).
// Needs library: "Adafruit PWM Servo Driver Library" (Sketch > Include Library > Manage Libraries)
// Protocol (115200 baud), one line per command:  A base shoulder elbow wrist gripper\n
// Example: A 90 60 120 90 90      -> replies "OK" when the move finishes.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int N = 5;
const int CH[N] = {0, 1, 2, 3, 4};            // PCA9685 channel of: base, shoulder, elbow, wrist, spare  <-- EDIT
const float MIN_A[N] = {0, 15, 0, 0, 0};      // safety limits (deg) - tune for YOUR arm
const float MAX_A[N] = {180, 165, 180, 180, 180};
const int PULSE_MIN_US = 500;                 // pulse at 0 deg   (MG995 / MG90S)
const int PULSE_MAX_US = 2400;                // pulse at 180 deg
const float STEP_DEG = 1.0;                   // degrees per tick
const int   STEP_MS  = 12;                    // ms per tick -> ~80 deg/s

float cur[N] = {90, 90, 90, 90, 90};
float tgt[N] = {90, 90, 90, 90, 90};
String line;

void writeServo(int i, float angle) {
  int us = map((long)(angle * 10), 0, 1800, PULSE_MIN_US, PULSE_MAX_US);
  pwm.writeMicroseconds(CH[i], us);
```cpp
// 5-DOF arm driver for Arduino Mega + PCA9685 16-channel PWM board (I2C).
// Needs library: "Adafruit PWM Servo Driver Library" (Sketch > Include Library > Manage Libraries)
// Protocol (115200 baud), one line per command:  A base shoulder elbow wrist gripper\n
// Example: A 90 60 120 90 90      -> replies "OK" when the move finishes.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int N = 5;
const int CH[N] = {0, 1, 2, 3, 4};            // PCA9685 channel of: base, shoulder, elbow, wrist, spare  <-- EDIT
const float MIN_A[N] = {0, 15, 0, 0, 0};      // safety limits (deg) - tune for YOUR arm
const float MAX_A[N] = {180, 165, 180, 180, 180};
const int PULSE_MIN_US = 500;                 // pulse at 0 deg   (MG995 / MG90S)
const int PULSE_MAX_US = 2400;                // pulse at 180 deg
const float STEP_DEG = 1.0;                   // degrees per tick
const int   STEP_MS  = 12;                    // ms per tick -> ~80 deg/s

float cur[N] = {90, 90, 90, 90, 90};
float tgt[N] = {90, 90, 90, 90, 90};
String line;

void writeServo(int i, float angle) {
  int us = map((long)(angle * 10), 0, 1800, PULSE_MIN_US, PULSE_MAX_US);
  pwm.writeMicroseconds(CH[i], us);
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);                         // 50 Hz for analog servos
  delay(10);
  for (int i = 0; i < N; i++) writeServo(i, cur[i]);
  Serial.println("READY");
}

void moveToTarget() {
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < N; i++) {
      float d = tgt[i] - cur[i];
      if (fabs(d) > STEP_DEG) { cur[i] += (d > 0 ? STEP_DEG : -STEP_DEG); moving = true; }
      else cur[i] = tgt[i];
      writeServo(i, cur[i]);
    }
    delay(STEP_MS);
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.length() > 0 && line[0] == 'A') {
        float v[N];
        int idx = 0, start = 1;
        for (int p = 1; p <= (int)line.length() && idx < N; p++) {
          if (p == (int)line.length() || line[p] == ' ') {
            String tok = line.substring(start, p);
            tok.trim();
            if (tok.length()) v[idx++] = tok.toFloat();
            start = p + 1;
          }
        }
        if (idx == N) {
          for (int i = 0; i < N; i++) tgt[i] = constrain(v[i], MIN_A[i], MAX_A[i]);
          moveToTarget();
          Serial.println("OK");
        } else Serial.println("ERR");
      }
      line = "";
    } else line += c;
  }
}

```

}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);                         // 50 Hz for analog servos
  delay(10);
  for (int i = 0; i < N; i++) writeServo(i, cur[i]);
  Serial.println("READY");
}

void moveToTarget() {
  bool moving = true;
  while (moving) {
    moving = false;
    for (int i = 0; i < N; i++) {
      float d = tgt[i] - cur[i];
      if (fabs(d) > STEP_DEG) { cur[i] += (d > 0 ? STEP_DEG : -STEP_DEG); moving = true; }
      else cur[i] = tgt[i];
      writeServo(i, cur[i]);
    }
    delay(STEP_MS);
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line.trim();
      if (line.length() > 0 && line[0] == 'A') {
        float v[N];
        int idx = 0, start = 1;
        for (int p = 1; p <= (int)line.length() && idx < N; p++) {
          if (p == (int)line.length() || line[p] == ' ') {
            String tok = line.substring(start, p);
            tok.trim();
            if (tok.length()) v[idx++] = tok.toFloat();
            start = p + 1;
          }
        }
        if (idx == N) {
          for (int i = 0; i < N; i++) tgt[i] = constrain(v[i], MIN_A[i], MAX_A[i]);
          moveToTarget();
          Serial.println("OK");
        } else Serial.println("ERR");
      }
      line = "";
    } else line += c;
  }
}
