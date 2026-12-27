// ===== Task II: 坡道 (不巡线, 直接往前走) =====
// 1. 直走 -> 2. 上坡 (测坡度, 显示在 LCD) -> 3. 坡顶停 4 秒 -> 4. 原地转 360°
// 5. 继续直走下坡 -> 6. 下坡走完停车, LCD 显示坡度
// 接线: MPU-6050  VCC->5V  GND->GND  SCL->A5  SDA->A4
//       L298N IN4 -> D1 (原来在 A4)   循迹传感器这次不用, 可以不接
// 上传前: 关电池开关 (D1 接着电机, 上传时轮子可能抖)

#include <LiquidCrystal.h>
#include <Wire.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- 电机引脚 ----
const int IN1 = A1;   // 左电机
const int IN2 = A2;
const int IN3 = A3;   // 右电机
const int IN4 = 1;    // ★ 从 A4 改到 D1
const int ENA = 3;
const int ENB = 11;

// ---- 速度 ----
const int BASE_L = 255;
const int BASE_R = 197;          // 右轮补偿, 车走不直就改这个 (往左偏 -> 加大, 往右偏 -> 减小)
const int FLAT_PCT  = 85;        // 平地速度 %  ★改: 65 -> 85, 冲坡前有速度
const int CLIMB_PCT = 100;       // 上坡速度 %  ★改: 90 -> 100
const bool CLIMB_FULL = true;    // ★新增: 上坡时两个轮子都用满 255 (不做右轮补偿), 力气最大
const int DOWN_PCT  = 50;        // 下坡速度 %
const int MIN_PWM   = 120;       // 低于这个电机转不动

// ---- 坡道判断 ----
const float RAMP_ON_DEG  = 5.0;   // ★改: 7 -> 5, 更早发现上坡、更早加速
//  // 倾斜超过它 = 在坡上
const float FLAT_DEG     = 3.0;  // 倾斜小于它 = 平地
const unsigned long CONFIRM_MS     = 100;   // ★改: 200 -> 100
//   // 上坡要持续这么久才算 (防颠簸)
const unsigned long TOP_CONFIRM_MS = 80;    // 到顶要持续这么久才算
const unsigned long TOP_STOP_MS    = 4000;  // 坡顶停 4 秒
const unsigned long END_EXTRA_MS   = 500;   // 下坡到平地后再走一点再停

// ---- 原地转 360° ----
const int SPIN_PWM = 200;          // 转不动就加大
const float SPIN_EARLY_DEG = 15.0; // 转多了就加大, 转少了就减小

// ---- 安全 ----
const unsigned long NO_RAMP_MS   = 20000;  // 开出去 20 秒还没上坡就停
const unsigned long SPIN_MAX_MS  = 10000;  // 转 10 秒还没转完就停
const unsigned long DOWN_MAX_MS  = 10000;  // 转完后 10 秒就停

// ---- 状态 ----
enum State { ST_FLAT, ST_CLIMB, ST_TOP, ST_SPIN, ST_DOWN, ST_END };
State state = ST_FLAT;
const int MPU_ADDR = 0x68;
float g0x, g0y, g0z, gbx, gby, gbz, fax, fay, faz;
float upx = 0, upy = 0, upz = 0;
float tiltDeg = 0, yawDeg = 0;
float rampSum = 0; long rampCnt = 0; float rampAngle = 0;
bool mpuOk = false, sawDown = false;
unsigned long stateStart = 0, holdSince = 0, lastImu = 0, lastLcd = 0, flatSince = 0;

// ---- 电机 ----
void motor(int inA, int inB, int en, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm != 0 && abs(pwm) < MIN_PWM) pwm = (pwm > 0) ? MIN_PWM : -MIN_PWM;
  digitalWrite(inA, pwm > 0 ? HIGH : LOW);
  digitalWrite(inB, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}
void drive(int l, int r) { motor(IN1, IN2, ENA, l); motor(IN3, IN4, ENB, r); }
void forward(int pct) { drive((long)BASE_L * pct / 100, (long)BASE_R * pct / 100); }
void stopCar() { drive(0, 0); }

void setState(State s) { state = s; stateStart = millis(); holdSince = 0; }

// ================= ★新增(Task II): MPU-6050 =================
void mpuWrite(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int read16() {                              // 先高字节, 后低字节
  int h = Wire.read();
  int l = Wire.read();
  return (int16_t)((h << 8) | l);
}

// 读原始数据: 加速度 ax ay az, 陀螺仪 gx gy gz
bool mpuRead(int &ax, int &ay, int &az, int &gx, int &gy, int &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14) != 14) return false;
  ax = read16(); ay = read16(); az = read16();
  read16();                                 // 温度, 不用
  gx = read16(); gy = read16(); gz = read16();
  return true;
}

bool mpuInit() {
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);          // 线没接好时不会卡死
#endif
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;   // 找不到 MPU-6050
  mpuWrite(0x6B, 0x00);   // 唤醒
  mpuWrite(0x1A, 0x03);   // 内部低通滤波 44 Hz, 减少电机震动
  mpuWrite(0x1B, 0x00);   // 陀螺仪 ±250 °/s  (131 = 1 °/s)
  mpuWrite(0x1C, 0x00);   // 加速度 ±2 g
  delay(100);
  return true;
}

// 车静止平放时调用: 记住"水平"的方向和陀螺仪零点
void mpuCalibrate() {
  long sx = 0, sy = 0, sz = 0, sgx = 0, sgy = 0, sgz = 0;
  int ax, ay, az, gx, gy, gz, n = 0;
  for (int i = 0; i < 200; i++) {
    if (mpuRead(ax, ay, az, gx, gy, gz)) {
      sx += ax; sy += ay; sz += az; sgx += gx; sgy += gy; sgz += gz; n++;
    }
    delay(3);
  }
  if (n == 0) { mpuOk = false; return; }
  float x = (float)sx / n, y = (float)sy / n, z = (float)sz / n;
  float len = sqrt(x * x + y * y + z * z);
  g0x = x / len; g0y = y / len; g0z = z / len;
  gbx = (float)sgx / n; gby = (float)sgy / n; gbz = (float)sgz / n;
  fax = x; fay = y; faz = z;
}

// 每 5 ms 读一次: 算倾斜角 tiltDeg, 原地转时累加转过的角度 yawDeg
void updateImu() {
  unsigned long nowUs = micros();
  if (nowUs - lastImu < 5000) return;
  float dt = (nowUs - lastImu) / 1000000.0;
  lastImu = nowUs;

  int ax, ay, az, gx, gy, gz;
  if (!mpuRead(ax, ay, az, gx, gy, gz)) return;

  // 加速度低通滤波 (去掉震动), 再算和"水平"方向的夹角
  const float k = 0.08;
  fax += k * (ax - fax); fay += k * (ay - fay); faz += k * (az - faz);
  float len = sqrt(fax * fax + fay * fay + faz * faz);
  if (len < 1) return;
  float ux = fax / len, uy = fay / len, uz = faz / len;
  float c = ux * g0x + uy * g0y + uz * g0z;
  c = constrain(c, -1.0, 1.0);
  float ang = acos(c) * 57.2958;

  // 倾斜方向: 跟上坡方向相同 = 正, 相反 (下坡) = 负
  float dx = ux - g0x, dy = uy - g0y, dz = uz - g0z;
  if (upx != 0 || upy != 0 || upz != 0) {
    if (dx * upx + dy * upy + dz * upz < 0) ang = -ang;
  }
  tiltDeg = ang;

  // 绕竖直轴的转速 (°/s), 和 MPU 怎么摆没关系
  float rate = ((gx - gbx) * g0x + (gy - gby) * g0y + (gz - gbz) * g0z) / 131.0;
  yawDeg += rate * dt;
}

void showImuError() {
  lcd.clear();
  lcd.print("MPU6050 ERROR");
  lcd.setCursor(0, 1);
  lcd.print("Check A4 A5 5V");
}


// ================= 初始化 =================
void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  stopCar();

  lcd.begin(16, 2);
  lcd.print("Task II  E10");
  mpuOk = mpuInit();
  if (!mpuOk) { showImuError(); while (true) {} }

  for (int i = 3; i > 0; i--) {          // 车平放, 不要碰
    lcd.setCursor(0, 1);
    lcd.print("Flat+Still ");
    lcd.print(i);
    lcd.print("    ");
    delay(1000);
  }
  lcd.setCursor(0, 1);
  lcd.print("Calibrating...  ");
  mpuCalibrate();
  if (!mpuOk) { showImuError(); while (true) {} }
  lastImu = micros();
  lcd.clear();
  setState(ST_FLAT);
}

// ================= LCD =================
void showLcd(const char *msg) {
  lcd.setCursor(0, 0);
  lcd.print("A");
  lcd.print(tiltDeg, 1);
  lcd.print(" Ramp");
  lcd.print(rampAngle, 1);
  lcd.print("    ");
  lcd.setCursor(0, 1);
  lcd.print(msg);
}

// ================= 主循环 =================
void loop() {
  updateImu();
  unsigned long now = millis();
  unsigned long t = now - stateStart;
  char buf[17];

  switch (state) {
    case ST_FLAT:                                   // 平地直走, 等上坡
      forward(FLAT_PCT);
      if (tiltDeg > RAMP_ON_DEG) {
        if (holdSince == 0) holdSince = now;
        if (now - holdSince >= CONFIRM_MS) {
          float len = sqrt(fax * fax + fay * fay + faz * faz);
          upx = fax / len - g0x; upy = fay / len - g0y; upz = faz / len - g0z;  // 记住上坡方向
          setState(ST_CLIMB);
        }
      } else holdSince = 0;
      if (t > NO_RAMP_MS) setState(ST_END);
      strcpy(buf, "Go...           ");
      break;

    case ST_CLIMB:                                  // 上坡, 记录坡度
      if (CLIMB_FULL) drive(255, 255); else forward(CLIMB_PCT);   // ★改
      if (tiltDeg > RAMP_ON_DEG) {
        rampSum += tiltDeg; rampCnt++;
        rampAngle = rampSum / rampCnt;
      }
      if (tiltDeg < FLAT_DEG) {                     // 变平 = 到坡顶
        if (holdSince == 0) holdSince = now;
        if (now - holdSince >= TOP_CONFIRM_MS) { stopCar(); setState(ST_TOP); }
      } else holdSince = 0;
      strcpy(buf, "Climbing        ");
      break;

    case ST_TOP: {                                  // 坡顶停 4 秒
      stopCar();
      unsigned long left = (t < TOP_STOP_MS) ? TOP_STOP_MS - t : 0;
      snprintf(buf, sizeof(buf), "TOP stop %lu.%lus  ", left / 1000, (left % 1000) / 100);
      if (t >= TOP_STOP_MS) { yawDeg = 0; setState(ST_SPIN); }
      break;
    }

    case ST_SPIN:                                   // 原地转 360°
      drive(SPIN_PWM, -SPIN_PWM);
      snprintf(buf, sizeof(buf), "Spin %d%c        ", (int)fabs(yawDeg), (char)223);
      if (fabs(yawDeg) >= 360.0 - SPIN_EARLY_DEG || t > SPIN_MAX_MS) {
        stopCar();
        delay(300);
        setState(ST_DOWN);
      }
      break;

    case ST_DOWN:                                   // 继续走, 下坡走完停车
      if (tiltDeg < -RAMP_ON_DEG) sawDown = true;
      forward(sawDown ? DOWN_PCT : FLAT_PCT);
      if (sawDown && fabs(tiltDeg) < FLAT_DEG) {
        if (flatSince == 0) flatSince = now;
        if (now - flatSince >= END_EXTRA_MS) setState(ST_END);
      } else flatSince = 0;
      if (t > DOWN_MAX_MS) setState(ST_END);
      strcpy(buf, sawDown ? "Down            " : "Go...           ");
      break;

    case ST_END:                                    // 停车, 显示坡度
      stopCar();
      strcpy(buf, "DONE            ");
      break;
  }

  if (now - lastLcd >= 200) {
    lastLcd = now;
    showLcd(buf);
  }
}
