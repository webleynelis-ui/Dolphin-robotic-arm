#pragma once
#include <Arduino.h>

float square(float n);
float sgn(float num);

void inverse_operation(float x, float y, float z, float* outA, float* outB, float* outC);
void alg_positive_operation(float a, float b, float c, float* x, float* y, float* z);
bool check_angle(float a, float b, float c);
void run_with_velocity(float vx, float vy, float vz, float deltaTime);

// arm_math.h 末尾加
extern float absoluteX, absoluteY, absoluteZ;
