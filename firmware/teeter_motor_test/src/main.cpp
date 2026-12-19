#include <Arduino.h>

// Motor test for the Arduino Nano and HG7881/L9110 motor driver.
// Keep the robot supported with its wheels off the ground.
const uint8_t PIN_MOTOR_A = 5;  // D5
const uint8_t PIN_MOTOR_B = 6;  // D6
const uint8_t TEST_PWM = 143;   // About 4.5 V at 8 V supply, matching the original test's fallback.
const unsigned long RUN_MS = 5000;
const unsigned long PAUSE_MS = 1000;
const unsigned long RAMP_MS = 300;

void applyMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(PIN_MOTOR_A, speed);
    digitalWrite(PIN_MOTOR_B, LOW);
  } else if (speed < 0) {
    digitalWrite(PIN_MOTOR_A, LOW);
    analogWrite(PIN_MOTOR_B, -speed);
  } else {
    digitalWrite(PIN_MOTOR_A, LOW);
    digitalWrite(PIN_MOTOR_B, LOW);
  }
}

void runMotor(int direction, const char *name) {
  Serial.print(name);
  Serial.print(F(": PWM "));
  Serial.print(TEST_PWM);
  Serial.println(F(" for 5 s"));

  const unsigned long start = millis();
  unsigned long lastPrint = 0;
  while (millis() - start < RUN_MS) {
    const unsigned long elapsed = millis() - start;
    float ramp = 1.0f;
    if (elapsed < RAMP_MS) {
      ramp = (float)elapsed / RAMP_MS;
    } else if (elapsed > RUN_MS - RAMP_MS) {
      ramp = (float)(RUN_MS - elapsed) / RAMP_MS;
    }

    const int speed = (int)(TEST_PWM * ramp + 0.5f);
    applyMotor(direction * speed);
    digitalWrite(LED_BUILTIN, (elapsed / 100) & 1);

    if (elapsed - lastPrint >= 1000) {
      lastPrint = elapsed;
      Serial.print(F("  "));
      Serial.print(elapsed / 1000);
      Serial.println(F(" s"));
    }
    delay(5);
  }

  applyMotor(0);
  digitalWrite(LED_BUILTIN, LOW);
}

void setup() {
  pinMode(PIN_MOTOR_A, OUTPUT);
  pinMode(PIN_MOTOR_B, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  applyMotor(0);

  Serial.begin(9600);
  delay(300);
  Serial.println();
  Serial.println(F("Teeter motor test - keep wheels off the ground."));
  Serial.println(F("Starting in 3 s; PWM assumes an 8 V motor supply."));
  for (uint8_t i = 0; i < 6; i++) {
    digitalWrite(LED_BUILTIN, i & 1);
    delay(500);
  }

  runMotor(1, "FORWARD");
  Serial.println(F("stop"));
  delay(PAUSE_MS);
  runMotor(-1, "REVERSE");
  Serial.println(F("stop. Done. Press reset to run it again."));
}

void loop() {
  digitalWrite(LED_BUILTIN, (millis() / 1000) & 1);
  delay(50);
}
