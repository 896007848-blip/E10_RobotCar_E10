// ===== Task III: 超声波避障 (不巡线, 直接往前走) =====
// 远 (> SLOW_CM)        : 正常速度前进
// 中 (STOP_CM ~ SLOW_CM): 减速, 越近越慢
// 近 (< STOP_CM)        : 停车 1 秒 -> 后退一点 -> 原地右转直到前面没东西 -> 继续前进
//                         (AVOID = false 时只停车, 障碍拿走后自动继续)
//
// 接线 (HC-SR04): VCC -> 5V   GND -> GND   Trig -> D13   Echo -> D12
//   D13 原来接右循迹传感器, D12 原来接左编码器: 这两根信号线先拔掉
// 上传前: 关电池开关

#include <LiquidCrystal.h>
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- 电机引脚 (和 Task II 一样) ----
const int IN1 = A1;   // 左电机
const int IN2 = A2;
const int IN3 = A3;   // 右电机
const int IN4 = 1;    // D1
const int ENA = 3;
const int ENB = 11;

// ---- 超声波 ----
const int TRIG = 13;
const int ECHO = 12;

// ---- 距离门槛 (cm) ----
const int SLOW_CM  = 60;   // 小于它开始减速  ★改: 40 -> 60, 更早减速
const int STOP_CM  = 25;   // 小于它停车      ★改: 20 -> 25, 留出刹车距离
const int CLEAR_CM = 60;   // 转弯时, 前面超过这个距离 = 路通了

// ---- 速度 ----
const int BASE_L = 255;
const int BASE_R = 197;    // 右轮补偿, 车走不直就改这个 (往左偏 -> 加大, 往右偏 -> 减小)
const int GO_PCT   = 55;   // 正常速度 %  ★改: 65 -> 55
const int SLOW_PCT = 45;   // 最慢速度 % (快到 STOP_CM 时)
const int MIN_PWM  = 120;  // 低于这个电机转不动
const int TURN_PWM = 190;  // 原地转弯力度 (转不动就加大)

// ---- 避障动作 ----
const bool AVOID = false; // ★改: 只停车, 障碍拿走后自动继续                   // true = 停车后绕开; false = 只停车等障碍拿走
const unsigned long STOP_MS    = 1000;      // 停车时间
const unsigned long BACK_MS    = 300;       // 后退时间
const unsigned long EXTRA_TURN_MS = 150;    // 看到路通后再多转一点, 让车身也躲开
const unsigned long TURN_MAX_MS   = 3000;   // 一个方向转太久还没找到路, 就换另一边

// ---- 状态 ----
enum State { GO, STOPPED, BACKING, TURNING, EXTRA };
State state = GO;
unsigned long stateStart = 0, lastPing = 0, lastLcd = 0;
int distCm = 999;
int clearCount = 0;
bool turnRight = true;

// ---- 电机 ----
void motor(int inA, int inB, int en, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm != 0 && abs(pwm) < MIN_PWM) pwm = (pwm > 0) ? MIN_PWM : -MIN_PWM;
  digitalWrite(inA, pwm > 0 ? HIGH : LOW);
  digitalWrite(inB, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}
void drive(int l, int r) { motor(IN1, IN2, ENA, l); motor(IN3, IN4, ENB, r); }
void forward(int pct)    { drive((long)BASE_L * pct / 100, (long)BASE_R * pct / 100); }
void stopCar()           { drive(0, 0); }
void setState(State s)   { state = s; stateStart = millis(); }

// ---- 测距: 返回 cm, 没有回波 (太远) 返回 999 ----
int readDistance() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 25000);   // 最多等 25 ms (约 4 m)
  if (us == 0) return 999;
  return us / 58;
}

// ★改: 每 40 ms 测一次, 取最近 3 次的中间值 (去掉乱跳的)
// 没收到回波 (999) 时不当真, 连续 3 次都没有才算"前面没东西"
// (上一版: 只要有一次没收到回波就当成很远, 所以撞墙也不停)
void updateDistance() {
  if (millis() - lastPing < 40) return;
  lastPing = millis();
  static int h[3] = {999, 999, 999};
  static int misses = 0;
  int d = readDistance();
  if (d >= 999) {
    misses++;
    if (misses < 3) return;            // 偶尔没回波: 保持上一次的距离
  } else {
    misses = 0;
  }
  h[0] = h[1]; h[1] = h[2]; h[2] = d;
  int a = h[0], b = h[1], c = h[2];  // 取中间值
  if (a > b) { int x = a; a = b; b = x; }
  if (b > c) { int x = b; b = c; c = x; }
  if (a > b) { int x = a; a = b; b = x; }
  distCm = b;
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  stopCar();

  lcd.begin(16, 2);
  lcd.print("Task III  E10");
  for (int i = 3; i > 0; i--) {
    lcd.setCursor(0, 1);
    lcd.print("Start in ");
    lcd.print(i);
    lcd.print("      ");
    delay(1000);
  }
  lcd.clear();
  setState(GO);
}

void loop() {
  updateDistance();
  unsigned long t = millis() - stateStart;
  const char *msg = "";

  switch (state) {
    case GO:
      if (distCm < STOP_CM) {                         // 太近: 停
        stopCar();
        setState(STOPPED);
      } else if (distCm < SLOW_CM) {                  // 有点近: 减速, 越近越慢
        int pct = SLOW_PCT + (long)(GO_PCT - SLOW_PCT) * (distCm - STOP_CM) / (SLOW_CM - STOP_CM);
        forward(pct);
        msg = "SLOW";
      } else {                                        // 前面没东西: 正常走
        forward(GO_PCT);
        msg = "GO";
      }
      break;

    case STOPPED:
      stopCar();
      msg = "STOP";
      if (t >= STOP_MS) {
        if (AVOID) setState(BACKING);
        else if (distCm >= SLOW_CM) setState(GO);     // 只停车模式: 障碍拿走就继续
      }
      break;

    case BACKING:                                     // 后退一点, 留出转弯空间
      forward(-GO_PCT);
      msg = "BACK";
      if (t >= BACK_MS) {
        stopCar();
        clearCount = 0;
        setState(TURNING);
      }
      break;

    case TURNING:                                     // 原地转, 直到前面没东西
      if (turnRight) drive(TURN_PWM, -TURN_PWM);
      else           drive(-TURN_PWM, TURN_PWM);
      msg = turnRight ? "TURN R" : "TURN L";
      if (distCm > CLEAR_CM) clearCount++; else clearCount = 0;
      if (clearCount >= 2) setState(EXTRA);
      if (t > TURN_MAX_MS) {                          // 这边找不到路, 换另一边
        turnRight = !turnRight;
        setState(TURNING);
      }
      break;

    case EXTRA:                                       // 多转一点再走
      if (turnRight) drive(TURN_PWM, -TURN_PWM);
      else           drive(-TURN_PWM, TURN_PWM);
      msg = "TURN";
      if (t >= EXTRA_TURN_MS) {
        stopCar();
        setState(GO);
      }
      break;
  }

  if (millis() - lastLcd >= 200) {
    lastLcd = millis();
    lcd.setCursor(0, 0);
    lcd.print("Dist: ");
    if (distCm >= 999) lcd.print("far");
    else { lcd.print(distCm); lcd.print(" cm"); }
    lcd.print("        ");
    lcd.setCursor(0, 1);
    lcd.print(msg);
    lcd.print("            ");
  }
}
