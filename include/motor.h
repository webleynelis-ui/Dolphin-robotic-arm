#pragma once
#include <Arduino.h>
#include <ESP32Servo.h>

void em_motor_init(int pinA, int pinB, int pinC);

// 设定当前角度（上电姿态），通常在 setup 里用你实际的初始角度调用一次
void em_motor_set_current(float a, float b, float c);

// 设定目标角度（不会立刻跳转，会按速度缓动过去）
void em_motor_set_target(float a, float b, float c);

// 设定最大角速度（deg/s），默认给个60度/秒；可随时修改
void em_motor_set_speed(float speed_deg_per_s);

// 每次 loop() 都调用，内部按 dt 推进舵机角度向目标靠近
void em_motor_update();

// （保留老接口，仍然是“瞬移式”写角度——需要时可继续用）
void em_motor_run_by_angle(float a, float b, float c, int delayMs);
