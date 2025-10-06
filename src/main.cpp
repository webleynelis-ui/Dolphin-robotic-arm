// main.cpp
#include <Arduino.h>
#include "motor.h"
#include "arm_math.h"

// === 根据你的接线自行调整 ===
#define SERVO_PIN_A 13
#define SERVO_PIN_B 12
#define SERVO_PIN_C 14

// 初始姿态（与实际上电姿态一致更好，避免抖动）
float angleA = 90.0, angleB = 0.0, angleC = 180.0;

// 全局末端绝对坐标（arm_math.cpp 里会用 extern 引用）
float absoluteX = 0.0, absoluteY = 0.0, absoluteZ = 0.0;

// —— 速度模式（持续积分）相关 ——
// 设定的笛卡尔速度（单位与你的 run_with_velocity 一致，通常 mm/s）
static bool  velMode   = false;
static float vcmd_x    = 0.0f;
static float vcmd_y    = 0.0f;
static float vcmd_z    = 0.0f;
// 上一帧时间戳，用于计算 dt
static unsigned long lastVelStamp = 0;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("ESP32 Arm Control Ready.");
  Serial.println("Usage:");
  Serial.println("  s A B C          (set joint angles, deg)");
  Serial.println("  p X Y Z          (set end-effector position, mm)");
  Serial.println("  v vx vy vz       (enter velocity mode; mm/s)");
  Serial.println("  v 0 0 0          (stop velocity mode)");

  // 舵机初始化
  em_motor_init(SERVO_PIN_A, SERVO_PIN_B, SERVO_PIN_C);

  // 设置当前姿态（当前=目标），防止上电跳变
  em_motor_set_current(angleA, angleB, angleC);

  // 设置最大角速度（度/秒）。需要更柔和可调小些，如 10~20
  em_motor_set_speed(20.0f);

  // 用初始角度计算一次末端坐标，保证一致性
  alg_positive_operation(angleA, angleB, angleC, &absoluteX, &absoluteY, &absoluteZ);

  lastVelStamp = millis();
}

void loop() {
  // 1) 电机更新：按最大角速度平滑逼近目标角度
  em_motor_update();

  // 2) 速度模式：每帧按速度积分（防止“一步到墙”）
  if (velMode) {
    unsigned long now = millis();
    float dt = (now - lastVelStamp) / 1000.0f;  // 秒
    lastVelStamp = now;

    // 夹取 dt，避免首帧过大或系统抖动
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.05f)  dt = 0.05f;   // 20Hz 上限

    // 速度积分 → IK → 设目标角度（由 em_motor_update 平滑执行）
    run_with_velocity(vcmd_x, vcmd_y, vcmd_z, dt);
  }

  // 3) 串口命令
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) return;

    if (input.startsWith("s ")) {
      int a, b, c;
      if (sscanf(input.c_str(), "s %d %d %d", &a, &b, &c) == 3) {
        if (check_angle(a, b, c)) {
          angleA = a; angleB = b; angleC = c;
          // 设置“目标角度”，由 em_motor_update() 平滑逼近
          em_motor_set_target(angleA, angleB, angleC);
          alg_positive_operation(angleA, angleB, angleC, &absoluteX, &absoluteY, &absoluteZ);
          Serial.printf("[target] angle=[%.2f, %.2f, %.2f]  pos=[%.2f, %.2f, %.2f]\n",
                        angleA, angleB, angleC, absoluteX, absoluteY, absoluteZ);
        } else {
          Serial.println("[warn] Invalid angle (out of range).");
        }
      } else {
        Serial.println("[err] Parse fail. Format: s A B C");
      }
    }
    else if (input.startsWith("p ")) {
      float x, y, z;
      if (sscanf(input.c_str(), "p %f %f %f", &x, &y, &z) == 3) {
        float ta, tb, tc;
        inverse_operation(x, y, z, &ta, &tb, &tc);
        if (check_angle(ta, tb, tc)) {
          absoluteX = x; absoluteY = y; absoluteZ = z;
          angleA = ta; angleB = tb; angleC = tc;
          em_motor_set_target(angleA, angleB, angleC);
          Serial.printf("[target] pos=[%.2f, %.2f, %.2f]  angle=[%.2f, %.2f, %.2f]\n",
                        absoluteX, absoluteY, absoluteZ, angleA, angleB, angleC);
        } else {
          Serial.println("[warn] Target out of range (IK invalid).");
        }
      } else {
        Serial.println("[err] Parse fail. Format: p X Y Z");
      }
    }
    else if (input.startsWith("v ")) {
      float vx, vy, vz;
      if (sscanf(input.c_str(), "v %f %f %f", &vx, &vy, &vz) == 3) {
        if (vx == 0.0f && vy == 0.0f && vz == 0.0f) {
          // 退出速度模式
          velMode = false;
          vcmd_x = vcmd_y = vcmd_z = 0.0f;
          Serial.println("[vel] stop.");
        } else {
          // 进入/更新速度模式
          vcmd_x = vx; vcmd_y = vy; vcmd_z = vz;
          velMode = true;
          lastVelStamp = millis();  // 重置时间，避免首帧 dt 过大
          Serial.printf("[vel] vx=%.3f vy=%.3f vz=%.3f (mm/s)\n", vx, vy, vz);
        }
      } else {
        Serial.println("[err] Parse fail. Format: v vx vy vz");
      }
    }
    else {
      Serial.println("[err] Invalid command. Use: s A B C | p X Y Z | v vx vy vz");
    }
  }
}
