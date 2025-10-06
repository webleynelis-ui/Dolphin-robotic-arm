// motor.cpp
#include "motor.h"

static Servo servoA, servoB, servoC;

// 当前角度 & 目标角度
static float curA = 90.0f, curB = 0.0f, curC = 180.0f;
static float tgtA = 90.0f, tgtB = 0.0f, tgtC = 180.0f;

// 最大角速度（度/秒）
static float maxSpeedDegPerSec = 10.0f;

// 时间推进
static unsigned long lastUpdateMs = 0;

static float _stepTowards(float cur, float tgt, float step) {
  if (cur < tgt) return (tgt - cur > step) ? (cur + step) : tgt;
  else          return (cur - tgt > step) ? (cur - step) : tgt;
}

void em_motor_init(int pinA, int pinB, int pinC) {
  servoA.setPeriodHertz(50);
  servoB.setPeriodHertz(50);
  servoC.setPeriodHertz(50);
  servoA.attach(pinA);
  servoB.attach(pinB);
  servoC.attach(pinC);

  // 上电时把当前角度写一次，防止抖动
  servoA.write((int)curA);
  servoB.write((int)curB);
  servoC.write((int)curC);

  lastUpdateMs = millis();
}

void em_motor_set_current(float a, float b, float c) {
  curA = tgtA = a;
  curB = tgtB = b;
  curC = tgtC = c;
  servoA.write((int)curA);
  servoB.write((int)curB);
  servoC.write((int)curC);
}

void em_motor_set_target(float a, float b, float c) {
  tgtA = a; tgtB = b; tgtC = c;
}

void em_motor_set_speed(float speed_deg_per_s) {
  if (speed_deg_per_s < 1.0f) speed_deg_per_s = 1.0f; // 不要为0
  maxSpeedDegPerSec = speed_deg_per_s;
}

void em_motor_update() {
  unsigned long now = millis();
  float dt = (now - lastUpdateMs) / 1000.0f; // s
  if (dt <= 0.0f) return;
  lastUpdateMs = now;

  // 本次允许变化的最大角度步长
  float step = maxSpeedDegPerSec * dt;

  // 逼近目标
  float nextA = _stepTowards(curA, tgtA, step);
  float nextB = _stepTowards(curB, tgtB, step);
  float nextC = _stepTowards(curC, tgtC, step);

  // 只在变化时写入
  if ((int)nextA != (int)curA) servoA.write((int)nextA);
  if ((int)nextB != (int)curB) servoB.write((int)nextB);
  if ((int)nextC != (int)curC) servoC.write((int)nextC);

  curA = nextA; curB = nextB; curC = nextC;
}

// 仍保留“立即写”的接口（兼容旧代码）
void em_motor_run_by_angle(float a, float b, float c, int delayMs) {
  servoA.write((int)a);
  servoB.write((int)b);
  servoC.write((int)c);
  Serial.printf("[控制] 舵机移动到(立即): A=%.2f, B=%.2f, C=%.2f\n", a, b, c);
  if (delayMs > 0) delay(delayMs);
}
