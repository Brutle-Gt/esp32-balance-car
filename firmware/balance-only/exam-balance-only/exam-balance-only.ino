// ============================================================
// 平衡小车 · 验收「只平衡 + 原地位置保持」版（基于 balance-ok-trim）
//
// 用途：验收的“平衡性能测试”（直立15s、轻推维持平衡）时使用；
//       不做视觉循迹、不自动前进。
//
// 基线：balance-ok.ino（能保持平衡的版本，角度参数保持 Kp=15/Ki=0.5/Kd=0.6）
// 实测：-5.0 比 -4.0 更能抗地砖坡度；恢复 angleTarget=-5.0。
// 本次新增「位置保持」：
//   - 编码器累计位移相对上电使能位置 > 死区时，外环给出回中速度目标；
//   - 速度环改为与最终循迹版一致的符号/增益（取反、限幅 ±4°）；
//   - 位置积分缓慢补偿地砖坡度，避免一直往一个方向滑走。
// 其他：
//   - motorCompL / motorCompR 左右电机占空比补偿
//   - 串口输出 dL、dR、L/R、实际 duty，便于标定
//   - 串口命令微调，不必每次都重新烧录
//
// 接线与 balance-ok 相同：
//   MPU6050 I2C：SDA=GPIO8，SCL=GPIO10
//   TB6612：STBY=4，PWMA=5，AIN1=6，AIN2=7，PWMB=15，BIN1=16，BIN2=17
//   编码器：L_A=11，L_B=12，R_A=13，R_B=14
//
// 串口命令（115200，行尾换行；命令字母大小写均可）：
//   C 0.90 1.00   设置左/右补偿系数（范围 0.5~1.5）
//   S 5           设置前进目标（编码器计数/20ms，0=原地；范围 -40~40）
//   Z             前进目标归零
//   R             打印当前状态
//
// 注意：
//   - S 命令会让车真正前进，先在空旷地面、能随时断电的环境使用；
//     正常平衡时保持速度目标为 0。
//   - 本版没有视觉循迹，也不会自动前进；仅用于验收平衡性能测试 / 备用。
//   - 补偿加在死区映射之后的实际 duty 上；默认 0.90/1.00 是沿用旧版
//     的起始值，不是本次实测结果，请用标定结果或串口命令微调。
// ============================================================

#include <Wire.h>
#include <math.h>
#include <ctype.h>
#include <stdio.h>

// ---------------- 引脚（与 S3.ino / 指导书接线一致） ----------------
const int SDA_PIN = 8;
const int SCL_PIN = 10;

const int STBY = 4;
const int PWMA = 5, AIN1 = 6, AIN2 = 7;   // 左电机
const int PWMB = 15, BIN1 = 16, BIN2 = 17; // 右电机

const int L_A = 11, L_B = 12; // 左编码器
const int R_A = 13, R_B = 14; // 右编码器

const uint8_t MPU = 0x68;
const float GYRO_SCALE = 131.0f; // ±250 dps -> 131 LSB/(°/s)

// ---------------- 速度环参数（改用最终循迹版已实测的强速度环，符号取反） ----------------
// 原指导书弱速度环（0.005/0.000025）既压不住滑走，方向对前进漂移也不对。
// 关闭位置环后 spdOff 仍打满 ±4、angle 摆动 ±3°：强速度环整体太硬，整体降档。
float speedKp = 0.10f;
float speedKi = 0.00006f;
float speedTarget = 0.0f;  // 手动 S 命令目标（左右编码器计数和/20ms）；0=自动位置保持
float speedFilter = 0.0f;
float speedIntegral = 0.0f;
float speedOffset = 0.0f;
const float SPEED_OFFSET_LIMIT = 2.5f;
const float SPEED_INTEGRAL_THRESHOLD = 160.0f;
// 关闭位置环后日志仍显示 spdOff 反复打满 ±4 → 强速度环本身在零速附近太强。
// 零速附近只保留 20% 增益，速度误差到 12 counts 才升到 100%（被推时仍全增益）。
const float SPEED_DEADBAND = 1.5f;
const float SPEED_GAIN_SOFT = 0.20f;
const float SPEED_GAIN_RAMP = 10.5f;

// ---------------- 原地位置保持外环 ----------------
// 位置误差是左右平均位移(counts)；输出是左右平均速度目标(counts/20ms)。
// 车往前滑(posErr>0) → 输出负速度目标 → 速度环让车往后倾回中。
const float POS_KP = 0.015f;           // 位置误差 → 速度目标（0.020 收小一点，防来回找位置）
const float POS_KI = 0.000015f;        // 位置积分，慢补偿持续坡度
const float POS_SPEED_LIMIT = 3.0f;    // 平均轮速目标限幅(counts/20ms)
const float POS_DEADBAND = 20.0f;      // 死区(counts)，小范围内不来回追
// 串口日志显示位置环在车静止时仍给出 vCmd 约 3～6，和强速度环一起形成俯仰极限环；
// 先关闭位置外环，验证“只靠强速度环保持零速”能否让平衡点附近安静下来。
const bool POSITION_HOLD_ENABLED = false;
float posIntegral = 0.0f;
long homePosL = 0, homePosR = 0;
float posErrDebug = 0.0f, speedCmdDebug = 0.0f;

// ---------------- 角度环参数（指导书数值，未改） ----------------
// 指导书：kp=25*0.6, ki=0.1, kd=1*0.6, target=-2.4
float angleKp = 15.0f;
float angleKi = 0.5f;
float angleKd = 0.6f;
float angleTarget = -5.0f; // 实测 -5.0 比 -4.0 更抗地砖坡度（验收平衡测试用）
float angleIntegral = 0.0f;

// ---------------- 滤波与安全 ----------------
const float COMP_ALPHA = 0.98f;          // 互补滤波系数
const float TILT_LIMIT = 30.0f;          // 超过该角度停止电机
const unsigned long START_DELAY_MS = 3000;
const unsigned long CONTROL_PERIOD_US = 5000; // 角度环 200 Hz
const unsigned long SPEED_PERIOD_MS = 20;     // 速度环 50 Hz

// ---------------- 电机输出（8 位 PWM） ----------------
const int MAX_PWM = 255;
const int MOTOR_DEADZONE = 10; // 低于此值不转；按实车调
const int MOTOR_MIN_PWM = 28;  // 刚能起步的占空比；按实车调
const int MOTOR_SIGN_L = 1;    // 左轮方向反了就改成 -1
const int MOTOR_SIGN_R = 1;    // 右轮方向反了就改成 -1

// ---------------- 直线补偿（本版新增） ----------------
// 左轮偏快时：把 motorCompL 调小，或把 motorCompR 调大。
// 1.0 = 不补偿。示例：实测 L/R=1.10 时，可取 motorCompL≈0.91、motorCompR=1.00。
float motorCompL = 0.90f;
float motorCompR = 1.00f;

// ---------------- 状态 ----------------
float angle = 0.0f;
float gyroX = 0.0f;
float gyroBiasX = 0.0f;
bool angleReady = false;

volatile long posL = 0, posR = 0;
volatile uint8_t prevL = 0, prevR = 0;
long lastPosL = 0, lastPosR = 0;

unsigned long lastControlUs = 0;
unsigned long lastSpeedMs = 0;
unsigned long bootMs = 0;
bool armed = false;

int16_t rawAy = 0, rawAz = 0, rawGx = 0;

// 标定遥测
float dLf = 0.0f, dRf = 0.0f; // 20ms 编码器计数低通值
int dutyL = 0, dutyR = 0;     // 补偿后实际写入的 8 位 PWM

// 串口命令缓冲
char cmdBuf[48];
uint8_t cmdLen = 0;

// 4 倍频正交解码表
static const int8_t QTBL[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(L_A) << 1) | digitalRead(L_B);
  posL -= QTBL[(prevL << 2) | s];
  prevL = s;
}

void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(R_A) << 1) | digitalRead(R_B);
  posR += QTBL[(prevR << 2) | s];
  prevR = s;
}

// ---------------- MPU6050 ----------------
void wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool rd(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

void initMPU() {
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  wr(0x6B, 0x00); // 唤醒
  delay(50);
  wr(0x1B, 0x00); // 陀螺仪 ±250 °/s
  wr(0x1C, 0x00); // 加速度 ±2 g
  wr(0x1A, 0x03); // DLPF
  delay(50);
}

void calibrateGyro() {
  long sum = 0;
  int n = 0;
  for (int i = 0; i < 500; i++) {
    uint8_t b[2];
    if (rd(0x43, b, 2)) { // GYRO_XOUT_H
      sum += (int16_t)((b[0] << 8) | b[1]);
      n++;
    }
    delay(2);
  }
  gyroBiasX = (n > 0) ? (float)sum / n : 0.0f;
}

bool readMPU() {
  uint8_t b[14];
  if (!rd(0x3B, b, 14)) return false;
  rawAy = (int16_t)((b[2] << 8) | b[3]);
  rawAz = (int16_t)((b[4] << 8) | b[5]);
  rawGx = (int16_t)((b[8] << 8) | b[9]);
  return true;
}

// ---------------- 电机 ----------------
void stopAll() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  ledcWrite(0, 0);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  ledcWrite(1, 0);
  dutyL = 0;
  dutyR = 0;
}

void setMotor(int side, int pwm) {
  int sign = (side == 0) ? MOTOR_SIGN_L : MOTOR_SIGN_R;
  int out = pwm * sign;
  int mag = abs(out);

  int in1 = (side == 0) ? AIN1 : BIN1;
  int in2 = (side == 0) ? AIN2 : BIN2;

  if (mag < MOTOR_DEADZONE) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    ledcWrite(side, 0);
    if (side == 0) dutyL = 0; else dutyR = 0;
    return;
  }

  int duty = map(mag, MOTOR_DEADZONE, MAX_PWM, MOTOR_MIN_PWM, MAX_PWM);
  duty = constrain(duty, 0, MAX_PWM);

  // 本版新增：按左右补偿系数缩放实际占空比（死区映射之后）
  float comp = (side == 0) ? motorCompL : motorCompR;
  duty = (int)((float)duty * comp + 0.5f);
  duty = constrain(duty, 0, MAX_PWM);
  if (side == 0) dutyL = duty; else dutyR = duty;

  if (out > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  ledcWrite(side, duty);
}

// ---------------- 控制 ----------------
void updateSpeed() {
  if (millis() - lastSpeedMs < SPEED_PERIOD_MS) return;
  lastSpeedMs = millis();

  long pl, pr;
  noInterrupts();
  pl = posL;
  pr = posR;
  interrupts();

  long dL = pl - lastPosL;
  long dR = pr - lastPosR;
  lastPosL = pl;
  lastPosR = pr;

  // 标定遥测：20ms 计数低通（约 0.4s 时间常数）
  dLf = dLf * 0.95f + (float)dL * 0.05f;
  dRf = dRf * 0.95f + (float)dR * 0.05f;

  // 手动 S 命令非 0 时照旧直接走；S=0 时启用位置保持。
  float speedCmd = speedTarget;
  posErrDebug = 0.0f;
  speedCmdDebug = speedCmd;
  if (POSITION_HOLD_ENABLED && fabs(speedTarget) < 0.01f) {
    float posErr = (((float)(pl - homePosL)) + ((float)(pr - homePosR))) * 0.5f;
    posErrDebug = posErr;
    if (fabs(posErr) < POS_DEADBAND) {
      posErr = 0.0f;
      posIntegral *= 0.98f; // 死区内不再积分，慢慢释放
    } else {
      posIntegral += posErr;
      posIntegral = constrain(posIntegral, -40000.0f, 40000.0f);
    }
    float vCmd = -(POS_KP * posErr + POS_KI * posIntegral);
    vCmd = constrain(vCmd, -POS_SPEED_LIMIT, POS_SPEED_LIMIT);
    speedCmd = vCmd * 2.0f; // 左右编码器之和
    speedCmdDebug = speedCmd;
  } else {
    posIntegral = 0.0f;
  }

  // 强速度环：取反、限幅 ±4°；零速附近降增益，避免编码器小计数把车抖起来；
  // 大误差/被推时仍用全增益，保留刚才“用力一推也能救回来”的力度。
  float diff = (float)(dL + dR) - speedCmd;
  speedFilter = diff * 0.3f + speedFilter * 0.7f;
  float speedEff = speedFilter;
  if (fabs(speedEff) < SPEED_DEADBAND) speedEff = 0.0f;
  if (fabs(speedEff) < SPEED_INTEGRAL_THRESHOLD) {
    speedIntegral += speedEff;
  } else {
    speedIntegral *= 0.95f;
  }
  speedIntegral = constrain(speedIntegral, -10000.0f, 10000.0f);
  float speedScale = SPEED_GAIN_SOFT + (1.0f - SPEED_GAIN_SOFT) *
                     constrain((fabs(speedEff) - SPEED_DEADBAND) / SPEED_GAIN_RAMP, 0.0f, 1.0f);
  // P 和 I 都随 speedScale 缩放，零速附近不会让积分把 spdOff 顶到 ±4。
  speedOffset = -(speedEff * speedKp + speedIntegral * speedKi) * speedScale;
  speedOffset = constrain(speedOffset, -SPEED_OFFSET_LIMIT, SPEED_OFFSET_LIMIT);
}

// ---------------- 串口命令 ----------------
void printUsage() {
  Serial.println("CMD: C <L> <R> | S <target> | Z | R");
}

void handleCommand(char *cmd) {
  cmd[0] = (char)toupper((unsigned char)cmd[0]);

  if (cmd[0] == 'C') {
    float l = 0.0f, r = 0.0f;
    if (sscanf(cmd + 1, "%f %f", &l, &r) == 2) {
      motorCompL = constrain(l, 0.5f, 1.5f);
      motorCompR = constrain(r, 0.5f, 1.5f);
      Serial.printf("[CMD] compL=%.2f compR=%.2f\n", motorCompL, motorCompR);
    } else {
      Serial.println("[CMD] usage: C 0.90 1.00");
    }
  } else if (cmd[0] == 'S') {
    float v = 0.0f;
    if (sscanf(cmd + 1, "%f", &v) == 1) {
      speedTarget = constrain(v, -40.0f, 40.0f);
      Serial.printf("[CMD] speedTarget=%.1f\n", speedTarget);
      if (fabs(speedTarget) > 0.01f) {
        Serial.println("[WARN] car will move; keep clear, power switch within reach");
      }
    } else {
      Serial.println("[CMD] usage: S 5");
    }
  } else if (cmd[0] == 'Z') {
    speedTarget = 0.0f;
    Serial.println("[CMD] speedTarget=0");
  } else if (cmd[0] == 'R') {
    float ratio = (fabs(dRf) > 0.5f) ? (fabs(dLf) / fabs(dRf)) : 0.0f;
    Serial.printf("[STATE] target=%.1f compL=%.2f compR=%.2f dutyL=%d dutyR=%d dL=%.1f dR=%.1f L/R=%.2f\n",
                  speedTarget, motorCompL, motorCompR, dutyL, dutyR, dLf, dRf, ratio);
  } else {
    printUsage();
  }
}

void pollSerial() {
  while (Serial.available() && cmdLen < sizeof(cmdBuf) - 1) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (c >= 32) {
      cmdBuf[cmdLen++] = c;
    }
  }
  if (cmdLen >= sizeof(cmdBuf) - 1) cmdLen = 0; // 无换行的超长输入直接丢弃
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // 8 位 PWM：匹配指导书的 0~255 增益
  ledcSetup(0, 20000, 8);
  ledcAttachPin(PWMA, 0);
  ledcSetup(1, 20000, 8);
  ledcAttachPin(PWMB, 1);
  stopAll();

  pinMode(L_A, INPUT_PULLUP);
  pinMode(L_B, INPUT_PULLUP);
  pinMode(R_A, INPUT_PULLUP);
  pinMode(R_B, INPUT_PULLUP);

  prevL = (digitalRead(L_A) << 1) | digitalRead(L_B);
  prevR = (digitalRead(R_A) << 1) | digitalRead(R_B);

  attachInterrupt(digitalPinToInterrupt(L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_B), isrR, CHANGE);

  initMPU();
  calibrateGyro();

  bootMs = millis();
  lastControlUs = micros();
  lastSpeedMs = millis();

  Serial.println("balance_ok_trim ready");
  printUsage();
  Serial.printf("speedKp=%.4f speedKi=%.6f angleKp=%.1f angleKi=%.2f angleKd=%.2f target=%.2f\n",
                speedKp, speedKi, angleKp, angleKi, angleKd, angleTarget);
  Serial.printf("gyroBiasX=%.1f motorCompL=%.2f motorCompR=%.2f\n",
                gyroBiasX, motorCompL, motorCompR);
}

void loop() {
  pollSerial();

  unsigned long nowUs = micros();
  if (nowUs - lastControlUs < CONTROL_PERIOD_US) return;

  float dt = (nowUs - lastControlUs) / 1e6f;
  lastControlUs = nowUs;
  dt = constrain(dt, 0.001f, 0.05f);

  if (!readMPU()) {
    stopAll();
    return;
  }

  // 角度：加速度计 + 陀螺仪互补滤波
  float accAngle = atan2f((float)rawAy, (float)rawAz) * 180.0f / PI;
  float gyroRate = ((float)rawGx - gyroBiasX) / GYRO_SCALE;

  if (!angleReady) {
    angle = accAngle;
    angleReady = true;
  }
  angle = COMP_ALPHA * (angle + gyroRate * dt) + (1.0f - COMP_ALPHA) * accAngle;
  gyroX = gyroRate;

  if (!armed && (millis() - bootMs > START_DELAY_MS)) {
    armed = true;
    // 以“使能瞬间”的位置作为位置保持原点
    homePosL = posL;
    homePosR = posR;
    posIntegral = 0.0f;
  }

  // 倾倒保护：未起竖或倾角过大时停机并清积分
  if (!armed || fabs(angle - angleTarget) > TILT_LIMIT) {
    stopAll();
    angleIntegral = 0.0f;
    speedIntegral = 0.0f;
    speedFilter = 0.0f;
    speedOffset = 0.0f;
    posIntegral = 0.0f;
    homePosL = posL;
    homePosR = posR;
    lastPosL = posL;
    lastPosR = posR;
    lastSpeedMs = millis();
    return;
  }

  updateSpeed();

  // 指导书角度环：速度环输出作为目标角度偏移
  float angleError = angle - angleTarget - speedOffset;
  if (fabs(angleError) < 0.05f) angleError = 0.0f;

  angleIntegral += angleError;
  angleIntegral = constrain(angleIntegral, -5000.0f, 5000.0f);

  float motorPwm = angleKp * angleError
                 + angleKi * angleIntegral
                 + angleKd * gyroX;
  motorPwm = constrain(motorPwm, -MAX_PWM, MAX_PWM);

  // 补偿在 setMotor 内部按左右系数作用到实际 duty 上
  setMotor(0, (int)motorPwm);
  setMotor(1, (int)motorPwm);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    float ratio = (fabs(dRf) > 0.5f) ? (fabs(dLf) / fabs(dRf)) : 0.0f;
    Serial.printf("angle=%6.2f spdOff=%5.2f pwm=%6.1f | dL=%5.1f dR=%5.1f L/R=%.2f | dutyL=%3d dutyR=%3d | tgt=%4.1f pos=%6.1f vCmd=%5.2f cL=%.2f cR=%.2f\n",
                  angle, speedOffset, motorPwm, dLf, dRf, ratio, dutyL, dutyR,
                  speedTarget, posErrDebug, speedCmdDebug, motorCompL, motorCompR);
  }
}
