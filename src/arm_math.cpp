#include "arm_math.h"
#include <math.h>
#include <motor.h>

float square(float n) { return n * n; }

float sgn(float num) {
  if (num > 0) return 1.0;
  else if (num < 0) return -1.0;
  else return 0.0;
}
static inline float clamp_sym(float v, float m) {          // 对称限幅 [-m, +m]
  if (v >  m) return  m;
  if (v < -m) return -m;
  return v;
}
static inline float clamp_minmax(float v, float lo, float hi) {  // 区间夹取 [lo, hi]
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
// arm_math.cpp
void inverse_operation(float x, float y, float z, float* outA, float* outB, float* outC) {
  // --- 1) 关节A：根据 atan2 计算，再在 {phi + 180*n} 分支里选一个让 A ∈ [0,180]
  const float k = 72.0f / 28.0f;               // 你的减速/映射系数
  float phi = degrees(atan2f(z, x));           // [-180, 180]
  float a = NAN;

  // 在 n ∈ {-2,-1,0,1,2} 里试，找一个 A 落在 [0,180] 的分支
  for (int n = -2; n <= 2; ++n) {
    float cand = 90.0f - k * (phi + 180.0f * n);
    if (cand >= 0.0f && cand <= 180.0f) { a = cand; break; }
  }
  // 如果还没找到，就就近截断（极少发生）
  if (isnan(a)) {
    float best = 90.0f - k * phi;
    // 用加/减 180° 扫描就近分支，取 |cand-中值| 最小者
    float bestErr = 1e9f;
    for (int n = -4; n <= 4; ++n) {
      float cand = 90.0f - k * (phi + 180.0f * n);
      float err = 0.0f;
      if (cand < 0.0f) err = -cand;
      else if (cand > 180.0f) err = cand - 180.0f;
      if (err < bestErr) { bestErr = err; best = cand; }
    }
    a = constrain(best, 0.0f, 180.0f);
  }

  // --- 2) B、C 的求解保持你原来的几何（与 A 的分支无关）
  float temp1 = degrees(atan((y - 65.5f) / (-sgn(x) * sqrtf(x * x + z * z) - 7.0f - 60.0f)));
  float num   = (135.0f * 135.0f
              + powf(-sgn(x) * sqrtf(x * x + z * z) - 7.0f - 60.0f, 2)
              + powf(y - 65.5f, 2) - 145.0f * 145.0f);
  float den   = (2.0f * 135.0f
              * sqrtf(powf(-sgn(x) * sqrtf(x * x + z * z) - 7.0f - 60.0f, 2)
                    + powf(y - 65.5f, 2)));
  float temp2 = degrees(acosf(num / den));
  float b = 180.0f - 69.0f - temp2 - temp1;

  float temp3 = degrees(acosf((145.0f * 145.0f + 135.0f * 135.0f
                 - powf(-sgn(x) * sqrtf(x * x + z * z) - 67.0f, 2)
                 - powf(y - 65.5f, 2)) / (2.0f * 145.0f * 135.0f)));
  float c = 180.0f - (83.5f + (180.0f - 69.0f - temp2 - temp1) - temp3);

  *outA = a; *outB = b; *outC = c;
}


// 正运动学
void alg_positive_operation(float a, float b, float c, float* x, float* y, float* z) {
  float temp = -(135.0 * cos(radians(111.0 - b)) + 145.0 * sin(radians((83.5 + b - (180.0 - c)) - b + 21.0)) + 67.0);
  *x = cos(radians((a - 90.0) / (72.0 / 28.0))) * temp;
  *y = 65.5 + 135.0 * sin(radians(111.0 - b)) - 145.0 * cos(radians((83.5 + b - (180.0 - c)) - b + 21.0));
  *z = -sin(radians((a - 90.0) / (72.0 / 28.0))) * temp;
}

bool check_angle(float a, float b, float c) {
  const float eps = 1e-2f;  // 0.01°
  if (a < -eps || a > 180.0f + eps) return false;
  if (b < -eps || b > 85.0f  + eps) return false;

  float minC = 140.0f - b;
  float maxC = (196.0f - b < 180.0f) ? (196.0f - b) : 180.0f;

  if (c < minC - eps || c > maxC + eps) return false;
  return true;
}



void run_with_velocity(float vx, float vy, float vz, float deltaTime) {
  // 末端绝对坐标由 main.cpp 定义，这里直接 extern 使用
  extern float absoluteX, absoluteY, absoluteZ;

  // 0) 防御性处理 dt（避免首帧过大/过小引发异常）
  if (deltaTime < 0.001f) deltaTime = 0.001f;
  if (deltaTime > 0.05f)  deltaTime = 0.05f;  // 20 Hz 上限

  // 1) 速度 → 单帧位移（单位沿用你的 mm/s）
  float dx = vx * deltaTime;
  float dy = vy * deltaTime;
  float dz = vz * deltaTime;

  // 2) 单帧步长限幅（防“一步到墙”），可按分辨率/频率调整
  const float STEP_MAX = 2.0f;         // 每轴每帧最多 2 mm
  dx = clamp_sym(dx, STEP_MAX);
  dy = clamp_sym(dy, STEP_MAX);
  dz = clamp_sym(dz, STEP_MAX);

  // 3) 积分到末端目标，并做工作空间软限位（示例范围，请按机构实际改）
  float nx = absoluteX + dx;
  float ny = absoluteY + dy;
  float nz = absoluteZ + dz;

  nx = clamp_minmax(nx,  -250.0f, 250.0f);
  ny = clamp_minmax(ny,    10.0f, 220.0f);
  nz = clamp_minmax(nz,  -250.0f, 250.0f);

  // 4) IK → 目标关节角
  float ta, tb, tc;
  inverse_operation(nx, ny, nz, &ta, &tb, &tc);  // 复用你现有的逆解
  // （逆解/角度约束沿用你文件里的实现）
  if (check_angle(ta, tb, tc)) {                  // 合法就更新
    absoluteX = nx; absoluteY = ny; absoluteZ = nz;
    em_motor_set_target(ta, tb, tc);             // 交给电机更新做“平滑逼近”
  } else {
    // 非法就丢弃这一步（不更新 absolute*），避免吸边抖动
    Serial.println("Invalid IK solution, hold position.");
  }
}

