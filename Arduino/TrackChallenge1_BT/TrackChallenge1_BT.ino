#include <LiquidCrystal.h>

// ================= 引脚 (保持你的接线) =================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int IN1 = A1;   // 左电机
const int IN2 = A2;
const int IN3 = A3;   // 右电机
const int IN4 = A4;
const int ENA = 3;    // 左电机 PWM
const int ENB = 11;   // 右电机 PWM

const int SENSOR_L = A5;   // 车的左传感器 OUT
const int SENSOR_R = 13;   // 车的右传感器 OUT

const int ENC_L = 12;      // 编码器 蓝线 (引脚变化中断 PCINT4)
const int ENC_R = 2;       // 编码器 紫线 (外部中断 INT0)

// ================= 可调参数 =================
// 传感器压在黑线上时 digitalRead 的值: 开机时自动校准 (见 setup)
int BLACK_L = HIGH;
int BLACK_R = HIGH;

// 电机速度 (右轮 197 为原来的校准补偿)
const int BASE_L = 255;
const int BASE_R = 197;
// 整体速度百分比: 先用 70~80 跑通, 稳了再往 100 加
const int SPEED_PCT = 60;

//   |pwm| < MIN_PWM/2  -> 直接停 (转弯时内侧轮停住, 转得更快)
//   其余低于 MIN_PWM   -> 提到 MIN_PWM, 保证真的在转
const int MIN_PWM = 120;

// 转弯: 先轻转, 同一边压线超过 HARD_TURN_MS 还没回来 => 急转
const int TURN_SLOW_PCT = 50;   // 轻转: 内侧轮比例  ★改: 35 -> 50, 纠偏更柔和
const int HARD_TURN_PCT = 0;    // 急转: 内侧轮比例, 负数 = 反转  ★改: -60 -> 0, 不反转, 防止原地打转
const unsigned long HARD_TURN_MS = 60;
// 转弯时外侧轮加速比例 (>100 = 比直行更快, 转得更猛; 最多到 255)
const int OUTER_BOOST_PCT = 110;   // ★改: 130 -> 110, 外侧轮少加速, 不容易摆过头
// 传感器离开黑线后, 继续按原方向再转这么久, 防止线从传感器下面"溜走"
const unsigned long TURN_HOLD_MS = 100;  // ★改: 250 -> 100, 离线后少转一会, 减少来回摆 (弯道冲出去由扫描找回)

// ★改: 丢线找回 (左右来回扫描)
// 两个传感器都超过 LOST_MS 没看到黑线 => 停止前进, 原地左右来回扫, 扫到线就继续跑
// 先朝最后看到线的一边扫 1 份时间, 再反方向扫 2 份, 再反方向 3 份 ... 越扫越大, 一定能找回
const bool ENABLE_SEARCH = true;             // ★改: false -> true
const unsigned long LOST_MS = 600;           // ★改: 300 -> 600, 直道上不容易误触发扫描
const int SEARCH_PWM = 150;                  // 原地转的力度 (太小电机转不动)
const unsigned long SWEEP_MS = 300;          // ★新增: 第一次扫描时间, 转不够角度就加大

// 终点: 两边同时压黑持续 FINISH_MS 就停车 (起跑后 MIN_RUN_MS 内不判断)
const bool STOP_AT_FINISH = true;
const unsigned long FINISH_MS  = 20;    // ★改: 100 -> 20, 终点黑线很窄, 两边同时压黑只有一瞬间
const unsigned long MIN_RUN_MS = 3000;

// ★新增(Task I): 定距离停车. 第 10 组 = 走 100 cm, 偶数组停 3 秒 (从下坡后的起点开始算)
const bool  ENABLE_DIST_STOP = true;
const float STOP_DIST_CM = 100.0;   // 走多远停车
const float COAST_CM     = 0.0;     // 刹车后车还会滑行的距离: 停得过头就填大一点, 会提前这么多 cm 刹车
const unsigned long STOP_MS = 3000; // 停车时间 (偶数组 3000, 奇数组 2000)

const bool ENABLE_TIME_LIMIT = false;       // ★改: 不设时间上限 (想恢复就改成 true)
const unsigned long RUN_LIMIT_MS  = 60000;  // 时限 60 秒, 只在 ENABLE_TIME_LIMIT = true 时生效
const unsigned long LCD_PERIOD_MS = 200;    // LCD / 串口刷新间隔

// 距离换算
const float PULSES_PER_REV    = 20.0;  // 码盘孔数
const float WHEEL_DIAMETER_CM = 6.5;   // 轮径
const float CM_PER_PULSE = WHEEL_DIAMETER_CM * 3.14159 / PULSES_PER_REV;

// ★新增(Task IV): 蓝牙遥控 (HC-05 接在 D0/D1, 即硬件串口)
const bool START_IN_BT = true;           // true: 开机直接进入蓝牙遥控 (发 A 切到自动循迹); false: 开机自动循迹 (发 M 切到遥控)
const bool DEBUG_SERIAL = false;         // 串口被蓝牙占用, 调试信息会发到手机上, 所以默认关
const unsigned long BT_DEADMAN_MS = 300; // ★改: 按住按钮时 App 会一直发字符; 超过 300 ms 没收到就自动停车 (松手即停)
const unsigned long BT_REPEAT_MS  = 250; // ★新增: 两次同样字符间隔小于它 = App 是"按住连发"型
const int BT_TURN_PWM = 150;             // 遥控转向时原地转的力度

// ★新增: 手机 App 每个按钮发的字符. 不同 App 不一样, 用 BT_Test.ino 按一下按钮, LCD 上就会显示它发的是什么, 然后改这里
const char CMD_FWD   = 'F';   // 前进
const char CMD_BACK  = 'B';   // 后退
const char CMD_LEFT  = 'L';   // 左转
const char CMD_RIGHT = 'R';   // 右转
const char CMD_STOP  = 'S';   // 停车 (松开按钮时 App 一般会发它)
const char CMD_FL    = 'G';   // 左前 (没有就不用管)
const char CMD_FR    = 'I';   // 右前
const char CMD_BL    = 'H';   // 左后
const char CMD_BR    = 'J';   // 右后
const char CMD_AUTO  = 'A';   // 切到自动循迹
const char CMD_MAN   = 'M';   // 回到遥控 (停车)

// ================= 状态 =================
enum Dir { DIR_STRAIGHT, DIR_LEFT, DIR_RIGHT };
Dir lastDir = DIR_STRAIGHT;

unsigned long startTime = 0;
unsigned long lastLcd = 0;
unsigned long turnSince = 0;      // 当前这次转弯开始的时间
unsigned long lastBlackSeen = 0;  // 最近一次单边压线的时间
Dir lastSide = DIR_STRAIGHT;
unsigned long lastSeenAny = 0;    // ★新增: 任意一个传感器最后一次看到黑线的时间
bool searching = false;           // ★新增: 是否正在扫描找线
unsigned long searchStart = 0;    // ★新增
Dir searchFirst = DIR_RIGHT;      // ★新增: 先往哪边扫
unsigned long bothBlackSince = 0;
volatile unsigned long pulsesL = 0, pulsesR = 0;
volatile bool lastEncL = false;
float distanceCm = 0;
bool finished = false;
bool stopping = false, stopDone = false;   // ★新增(Task I)
unsigned long stopStart = 0;               // ★新增(Task I)
bool btManual = false;                     // ★新增(Task IV): 当前是不是遥控模式
char btCmd = 'S';                          // ★新增(Task IV): 当前命令 F/B/L/R/S
int  btSpeedPct = 70;                      // ★新增(Task IV): 遥控速度百分比 (数字键 1-9 调)
unsigned long btLastCmd = 0;               // ★新增(Task IV)
bool btRepeat = false;                     // ★新增: App 是否按住连发 (自动判断)
bool leftBlack = false, rightBlack = false;
int pwmL = 0, pwmR = 0;

// ================= 编码器 (中断计数, 不怕 LCD 刷新时漏脉冲) =================
void isrEncR() { pulsesR++; }            // D2 上升沿

ISR(PCINT0_vect) {                       // D12 = PB4, 只数上升沿
  bool l = PINB & _BV(PB4);
  if (l && !lastEncL) pulsesL++;
  lastEncL = l;
}

void updateDistance() {
  noInterrupts();
  unsigned long l = pulsesL, r = pulsesR;
  interrupts();
  distanceCm = ((l + r) / 2.0) * CM_PER_PULSE;
}

// ================= 电机 (支持负数 = 反转) =================
void setOneMotor(int inA, int inB, int en, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (abs(pwm) < MIN_PWM / 2)  pwm = 0;
  else if (abs(pwm) < MIN_PWM) pwm = (pwm > 0) ? MIN_PWM : -MIN_PWM;
  digitalWrite(inA, pwm >= 0 ? HIGH : LOW);
  digitalWrite(inB, pwm >= 0 ? LOW : HIGH);
  analogWrite(en, abs(pwm));
}

void setMotors(int leftPwm, int rightPwm) {
  setOneMotor(IN1, IN2, ENA, leftPwm);
  setOneMotor(IN3, IN4, ENB, rightPwm);
}

void stopCar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// ================= 显示 =================
void printTime(unsigned long ms) {
  lcd.print(ms / 1000);
  lcd.print('.');
  lcd.print((ms % 1000) / 100);
}

void showRunning(unsigned long ms) {
  lcd.setCursor(0, 0);
  lcd.print("Dist:");
  lcd.print(distanceCm, 1);
  lcd.print(" cm   ");
  lcd.setCursor(0, 1);
  lcd.print("T");
  printTime(ms);
  lcd.print(" L");
  lcd.print(leftBlack ? 1 : 0);
  lcd.print(" R");
  lcd.print(rightBlack ? 1 : 0);
  lcd.print("  ");
}

// ★新增(Task I): 停车期间显示 剩余停车时间 + 距离 + 总时间
void showStop(unsigned long ms, unsigned long remainMs) {
  lcd.setCursor(0, 0);
  lcd.print("STOP ");
  printTime(remainMs);
  lcd.print("s    ");
  lcd.setCursor(0, 1);
  lcd.print(distanceCm, 1);
  lcd.print("cm T");
  printTime(ms);
  lcd.print("s ");
}

void showFinal(unsigned long ms, bool timeout) {
  updateDistance();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(timeout ? "Timeout " : "Finish ");
  printTime(ms);
  lcd.print("s");
  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print(distanceCm, 1);
  lcd.print(" cm");

  if (DEBUG_SERIAL) {   // ★改
    Serial.print(timeout ? "TIMEOUT " : "FINISH ");
    Serial.print(ms);
    Serial.print(" ms, dist=");
    Serial.println(distanceCm);
  }
}

void printDebug() {
  if (!DEBUG_SERIAL) return;   // ★新增(Task IV): 串口给蓝牙用, 不发调试信息
  // 例: raw=01 black=10 pwm=140/197 enc=123/120
  Serial.print("raw=");
  Serial.print(digitalRead(SENSOR_L));
  Serial.print(digitalRead(SENSOR_R));
  Serial.print(" black=");
  Serial.print(leftBlack ? 1 : 0);
  Serial.print(rightBlack ? 1 : 0);
  Serial.print(" pwm=");
  Serial.print(pwmL);
  Serial.print("/");
  Serial.print(pwmR);
  Serial.print(" enc=");
  Serial.print(pulsesL);
  Serial.print("/");
  Serial.println(pulsesR);
}

// ================= ★新增(Task IV): 切换到自动循迹 =================
void startAuto() {
  stopCar();
  lcd.clear();
  lcd.print("Auto mode");

  // 倒计时, 方便放到起跑线 (两个传感器都要在白色上!)
  for (int i = 3; i > 0; i--) {
    lcd.setCursor(0, 1);
    lcd.print("White! Start ");
    lcd.print(i);
    lcd.print("  ");
    delay(1000);
  }

  // 自动校准极性: 在白色上读 10 次, 多数值就是"白", 反面就是"黑"
  int highL = 0, highR = 0;
  for (int i = 0; i < 10; i++) {
    highL += digitalRead(SENSOR_L);
    highR += digitalRead(SENSOR_R);
    delay(5);
  }
  BLACK_L = (highL > 5) ? LOW : HIGH;
  BLACK_R = (highR > 5) ? LOW : HIGH;
  lcd.clear();

  // 状态清零, 从头开始计时和计距离
  noInterrupts(); pulsesL = 0; pulsesR = 0; interrupts();
  distanceCm = 0;
  stopping = false; stopDone = false; finished = false;
  searching = false; bothBlackSince = 0;
  lastDir = DIR_STRAIGHT; lastSide = DIR_STRAIGHT;
  pwmL = 0; pwmR = 0;
  startTime = millis();
  lastSeenAny = startTime;
  lastBlackSeen = startTime;
  btManual = false;
}

// ================= ★新增(Task IV): 蓝牙命令 =================
// 命令字符在上面 CMD_xxx 里改. 数字 0-9 调速度, q = 最快
void handleBluetooth() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    if (c >= 'a' && c <= 'z' && c != 'q') c -= 32;   // 小写转大写 (q 是 100% 速度, 留着)

    char cmd = 0;                                    // 统一成内部命令 F B L R S G I H J
    if      (c == CMD_FWD)   cmd = 'F';
    else if (c == CMD_BACK)  cmd = 'B';
    else if (c == CMD_LEFT)  cmd = 'L';
    else if (c == CMD_RIGHT) cmd = 'R';
    else if (c == CMD_STOP)  cmd = 'S';
    else if (c == CMD_FL)    cmd = 'G';
    else if (c == CMD_FR)    cmd = 'I';
    else if (c == CMD_BL)    cmd = 'H';
    else if (c == CMD_BR)    cmd = 'J';
    else if (c == CMD_MAN)   cmd = 'S';

    if (c >= '0' && c <= '9') {
      btSpeedPct = 40 + (c - '0') * 60 / 9;          // 0 -> 40%, 9 -> 100%
    } else if (c == 'q') {
      btSpeedPct = 100;
    } else if (c == CMD_AUTO) {
      startAuto();
    } else if (cmd != 0) {
      unsigned long t = millis();
      if (!btManual) stopCar();
      btManual = true;
      // ★新增: 自动判断 App 类型
      //   按住连发型: 同一字符很快重复到来 -> 松手后 BT_DEADMAN_MS 自动停
      //   点一下只发一次型: 再按一次同一个方向键 = 停车
      if (cmd == btCmd && cmd != 'S' && t - btLastCmd < BT_REPEAT_MS) {
        btRepeat = true;
      } else if (!btRepeat && cmd == btCmd && cmd != 'S') {
        cmd = 'S';
      }
      btCmd = cmd;
      btLastCmd = t;
    }
  }
}

void showManual() {
  lcd.setCursor(0, 0);
  lcd.print("BT Cmd:");
  lcd.print(btCmd);
  lcd.print(" Sp:");
  lcd.print(btSpeedPct);
  lcd.print("%  ");
  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print(distanceCm, 1);
  lcd.print("cm   ");
}

void runManual() {
  unsigned long now = millis();
  if (btRepeat && BT_DEADMAN_MS > 0 && btCmd != 'S' && now - btLastCmd > BT_DEADMAN_MS) btCmd = 'S';   // ★改: 只对连发型 App 生效

  int bl = (long)BASE_L * btSpeedPct / 100;
  int br = (long)BASE_R * btSpeedPct / 100;
  int turnR = (long)BT_TURN_PWM * BASE_R / BASE_L;    // 右轮同样做补偿

  switch (btCmd) {
    case 'F': pwmL =  bl;          pwmR =  br;          break;
    case 'B': pwmL = -bl;          pwmR = -br;          break;
    case 'L': pwmL = -BT_TURN_PWM; pwmR =  turnR;       break;
    case 'G': pwmL =  bl * 4 / 10; pwmR =  br;          break;   // 左前
    case 'I': pwmL =  bl;          pwmR =  br * 4 / 10; break;   // 右前
    case 'H': pwmL = -bl * 4 / 10; pwmR = -br;          break;   // 左后
    case 'J': pwmL = -bl;          pwmR = -br * 4 / 10; break;   // 右后
    case 'R': pwmL =  BT_TURN_PWM; pwmR = -turnR;       break;
    default:  pwmL = 0;            pwmR = 0;            break;
  }
  if (pwmL == 0 && pwmR == 0) stopCar();
  else setMotors(pwmL, pwmR);

  updateDistance();
  if (now - lastLcd >= LCD_PERIOD_MS) {
    lastLcd = now;
    showManual();
  }
}

// ================= 初始化 =================
void setup() {
  Serial.begin(9600);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_R, INPUT);
  pinMode(ENC_L, INPUT);
  pinMode(ENC_R, INPUT);
  stopCar();

  lcd.begin(16, 2);
  lcd.print("Track Challenge1");

  // ★改(Task IV): 倒计时和校准搬到 startAuto() 里
  if (START_IN_BT) {
    btManual = true;
    lcd.clear();
    lcd.print("Bluetooth ready");
  } else {
    startAuto();
  }

  // 开启编码器中断
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrEncR, RISING);
  lastEncL = digitalRead(ENC_L);
  PCMSK0 |= _BV(PCINT4);   // D12
  PCICR  |= _BV(PCIE0);

  startTime = millis();
  lastSeenAny = startTime;   // ★新增
}

// ================= 主循环 =================
void loop() {
  handleBluetooth();                        // ★新增(Task IV)
  if (btManual) { runManual(); return; }    // ★新增(Task IV): 遥控模式
  if (finished) return;

  unsigned long now = millis();
  unsigned long elapsed = now - startTime;

  // 超时停车
  if (ENABLE_TIME_LIMIT && elapsed >= RUN_LIMIT_MS) {   // ★改
    stopCar();
    finished = true;
    showFinal(RUN_LIMIT_MS, true);
    return;
  }

  // ★新增(Task I): 每圈都更新距离, 到了指定距离就停车 STOP_MS, 然后继续循迹
  updateDistance();
  if (ENABLE_DIST_STOP && !stopDone && !stopping && distanceCm >= STOP_DIST_CM - COAST_CM) {
    stopping = true;
    stopStart = now;
  }
  if (stopping) {
    stopCar();
    if (now - stopStart >= STOP_MS) {
      stopping = false;
      stopDone = true;
      lastSeenAny = now; lastBlackSeen = now;   // 防止一恢复就触发丢线扫描
      searching = false; bothBlackSince = 0;
    }
    if (now - lastLcd >= LCD_PERIOD_MS) {
      lastLcd = now;
      unsigned long used = now - stopStart;
      showStop(elapsed, used < STOP_MS ? STOP_MS - used : 0);
      printDebug();
    }
    return;
  }

  // 读传感器
  leftBlack  = (digitalRead(SENSOR_L) == BLACK_L);
  rightBlack = (digitalRead(SENSOR_R) == BLACK_R);
  if (leftBlack || rightBlack) {   // ★新增: 看到线就结束扫描
    lastSeenAny = now;
    searching = false;
  }

  const int baseL = (long)BASE_L * SPEED_PCT / 100;
  const int baseR = (long)BASE_R * SPEED_PCT / 100;

  if (leftBlack && !rightBlack) {
    // 线在左边 -> 向左转: 左轮减速, 压线太久就左轮反转急转
    if (lastDir != DIR_LEFT) turnSince = now;
    lastDir = DIR_LEFT;
    lastSide = DIR_LEFT;
    int pct = (now - turnSince > HARD_TURN_MS) ? HARD_TURN_PCT : TURN_SLOW_PCT;
    pwmL = (long)baseL * pct / 100;
    pwmR = constrain((long)baseR * OUTER_BOOST_PCT / 100, 0, 255);
    lastBlackSeen = now;
    bothBlackSince = 0;
  } else if (!leftBlack && rightBlack) {
    // 线在右边 -> 向右转: 右轮减速, 压线太久就右轮反转急转
    if (lastDir != DIR_RIGHT) turnSince = now;
    lastDir = DIR_RIGHT;
    lastSide = DIR_RIGHT;
    int pct = (now - turnSince > HARD_TURN_MS) ? HARD_TURN_PCT : TURN_SLOW_PCT;
    pwmL = constrain((long)baseL * OUTER_BOOST_PCT / 100, 0, 255);
    pwmR = (long)baseR * pct / 100;
    lastBlackSeen = now;
    bothBlackSince = 0;
  } else if (leftBlack && rightBlack) {
    // 两边都黑: 终点线 / 路口 / 急弯
    if (bothBlackSince == 0) bothBlackSince = now;
    if (STOP_AT_FINISH && elapsed > MIN_RUN_MS && now - bothBlackSince >= FINISH_MS) {
      stopCar();
      finished = true;
      showFinal(elapsed, false);
      return;
    }
    // 还没确认是终点: 保持上一刻的动作 (pwmL/pwmR 不变)
  } else {
    // 两边都白: 线在中间 -> 直行
    // 但刚转完弯的 TURN_HOLD_MS 内继续转 (pwmL/pwmR 保持不变), 防止冲出线
    bothBlackSince = 0;
    if (ENABLE_SEARCH && now - lastSeenAny > (LOST_MS > TURN_HOLD_MS ? LOST_MS : TURN_HOLD_MS)) {
      // ★改: 左右来回扫描找线
      if (!searching) {
        searching = true;
        searchStart = now;
        searchFirst = (lastSide == DIR_LEFT) ? DIR_LEFT : DIR_RIGHT;
      }
      // 第 k 段扫描时长 = k * SWEEP_MS, 方向每段换一次
      unsigned long t = now - searchStart, acc = 0;
      int k = 1;
      while (k < 30 && t >= acc + (unsigned long)k * SWEEP_MS) { acc += (unsigned long)k * SWEEP_MS; k++; }
      bool goLeft = (searchFirst == DIR_LEFT) == (k % 2 == 1);
      if (goLeft) { pwmL = -SEARCH_PWM; pwmR = SEARCH_PWM; }
      else        { pwmL = SEARCH_PWM;  pwmR = -SEARCH_PWM; }
    } else if (lastDir == DIR_STRAIGHT || now - lastBlackSeen > TURN_HOLD_MS) {
      pwmL = baseL;
      pwmR = baseR;
      lastDir = DIR_STRAIGHT;
    }
  }

  setMotors(pwmL, pwmR);

  // 限频刷新 LCD 和串口
  if (now - lastLcd >= LCD_PERIOD_MS) {
    lastLcd = now;
    updateDistance();
    showRunning(elapsed);
    printDebug();
  }
}