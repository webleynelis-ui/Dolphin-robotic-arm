#pragma once
#include <Arduino.h>
#include <ESP32Servo.h>

void em_motor_init(int pinA, int pinB, int pinC);
void em_motor_run_by_angle(float a, float b, float c, int delayMs);
