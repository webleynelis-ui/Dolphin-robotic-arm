#include "motor.h"

static Servo servoA, servoB, servoC;

void em_motor_init(int pinA, int pinB, int pinC) {
    servoA.setPeriodHertz(50);
    servoB.setPeriodHertz(50);
    servoC.setPeriodHertz(50);
    servoA.attach(pinA);
    servoB.attach(pinB);
    servoC.attach(pinC);
}

void em_motor_run_by_angle(float a, float b, float c, int delayMs) {
    servoA.write((int)a);
    servoB.write((int)b);
    servoC.write((int)c);
    Serial.printf("[控制] 舵机移动到: A=%.2f, B=%.2f, C=%.2f\n", a, b, c);
    if (delayMs > 0) delay(delayMs);
}
