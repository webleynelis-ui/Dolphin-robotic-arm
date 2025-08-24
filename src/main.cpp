#include <Arduino.h>
#include "motor.h"
#include "arm_math.h"

#define SERVO_PIN_A 13
#define SERVO_PIN_B 12
#define SERVO_PIN_C 14

float angleA = 90.0, angleB = 0.0, angleC = 180.0;
float absoluteX = 0.0, absoluteY = 0.0, absoluteZ = 0.0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("ESP32 Arm Control Ready. Use: s A B C | p X Y Z");

  em_motor_init(SERVO_PIN_A, SERVO_PIN_B, SERVO_PIN_C);
  alg_positive_operation(angleA, angleB, angleC, &absoluteX, &absoluteY, &absoluteZ);
  em_motor_run_by_angle(angleA, angleB, angleC, 500);
}

void loop() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.startsWith("s ")) {
      int a, b, c;
      if (sscanf(input.c_str(), "s %d %d %d", &a, &b, &c) == 3) {
        if (check_angle(a, b, c)) {
          angleA = a; angleB = b; angleC = c;
          em_motor_run_by_angle(angleA, angleB, angleC, 0);
          alg_positive_operation(angleA, angleB, angleC, &absoluteX, &absoluteY, &absoluteZ);
          Serial.printf("Moved to angle = [%.2f, %.2f, %.2f], Pos = [%.2f, %.2f, %.2f]\n",
                        angleA, angleB, angleC, absoluteX, absoluteY, absoluteZ);
        } else {
          Serial.println("Invalid angle");
        }
      }
    }
    else if (input.startsWith("p ")) {
      float x, y, z;
      if (sscanf(input.c_str(), "p %f %f %f", &x, &y, &z) == 3) {
        inverse_operation(x, y, z, &angleA, &angleB, &angleC);
        if (check_angle(angleA, angleB, angleC)) {
          absoluteX = x; absoluteY = y; absoluteZ = z;
          em_motor_run_by_angle(angleA, angleB, angleC, 0);
          Serial.printf("Moved to pos = [%.2f, %.2f, %.2f], Angle = [%.2f, %.2f, %.2f]\n",
                        absoluteX, absoluteY, absoluteZ, angleA, angleB, angleC);
        } else {
          Serial.println("Target out of range");
        }
      }
    } else {
      Serial.println("Invalid command. Use: s A B C | p X Y Z");
    }
  }
}
