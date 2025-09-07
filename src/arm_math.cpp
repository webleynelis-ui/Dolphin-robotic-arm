#include "arm_math.h"
#include <math.h>
#include <motor.h>



float square(float n) { return n * n; }

float sgn(float num) {
  if (num > 0) return 1.0;
  else if (num < 0) return -1.0;
  else return 0.0;
}

// 逆运动学
void inverse_operation(float x, float y, float z, float* outA, float* outB, float* outC) {
  float a = -degrees(atan(z / x)) * (72.0 / 28.0) + 90.0;
  float temp1 = degrees(atan((y - 65.5) / (-sgn(x) * sqrt(x * x + z * z) - 7.0 - 60.0)));
  float temp2 = degrees(acos((135.0 * 135.0 + square(-sgn(x) * sqrt(x * x + z * z) - 7.0 - 60.0) + square(y - 65.5) - 145.0 * 145.0) / (2.0 * 135.0 * sqrt(square(-sgn(x) * sqrt(x * x + z * z) - 7.0 - 60.0) + square(y - 65.5)))));
  float b = 180.0 - 69.0 - temp2 - temp1;
  float temp3 = degrees(acos((145.0 * 145.0 + 135.0 * 135.0 - square(-sgn(x) * sqrt(x * x + z * z) - 67.0) - square(y - 65.5)) / (2.0 * 145.0 * 135.0)));
  float c = 180.0 - (83.5 + (180.0 - 69.0 - temp2 - temp1) - temp3);
  *outA = a; *outB = b; *outC = c;
}

// 正运动学
void alg_positive_operation(float a, float b, float c, float* x, float* y, float* z) {
  float temp = -(135.0 * cos(radians(111.0 - b)) + 145.0 * sin(radians((83.5 + b - (180.0 - c)) - b + 21.0)) + 67.0);
  *x = cos(radians((a - 90.0) / (72.0 / 28.0))) * temp;
  *y = 65.5 + 135.0 * sin(radians(111.0 - b)) - 145.0 * cos(radians((83.5 + b - (180.0 - c)) - b + 21.0));
  *z = -sin(radians((a - 90.0) / (72.0 / 28.0))) * temp;
}

// 角度范围检查
bool check_angle(float a, float b, float c) {
  if (a < 0 || a > 180) return false;
  if (b < 0 || b > 85) return false;
  float minC = 140.0 - b;
  float maxC = (196.0 - b < 180.0) ? (196.0 - b) : 180.0;
  if (c < minC || c > maxC) return false;
  return true;
}


void run_with_velocity(float vx, float vy, float vz, float deltaTime) {
  // 全局末端位置（在 main.cpp 定义过的要用 extern 引入）
  extern float absoluteX, absoluteY, absoluteZ;
  // 1. 根据速度更新末端目标位置
  absoluteX += vx * deltaTime;
  absoluteY += vy * deltaTime;
  absoluteZ += vz * deltaTime;

  // 2. 用逆运动学计算舵机角度
  float targetA, targetB, targetC;
  inverse_operation(absoluteX, absoluteY, absoluteZ, &targetA, &targetB, &targetC);

  // 3. 检查角度是否有效并执行
  if (check_angle(targetA, targetB, targetC)) {
    em_motor_run_by_angle(targetA, targetB, targetC, 0);
  } else {
    Serial.println("Invalid IK solution, stop motion.");
  }
}