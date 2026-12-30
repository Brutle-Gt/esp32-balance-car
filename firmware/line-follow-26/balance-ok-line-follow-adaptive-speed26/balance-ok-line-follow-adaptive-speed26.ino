// ============================================================
// 平衡小车 · balance-ok + 直线补偿 + 视觉循迹（8 位 PWM）
//
// 基线：balance-ok.ino（能保持平衡的版本；平衡点按用户现场纠正为 -4.0°）
// 本版内容：
//   1) motorCompL / motorCompR：左右电机占空比补偿（中速工作点 0.90/1.00）
//   2) Wire1 读取视觉模块（ESP32S3-Cam，I2C 0x52，SDA=GPIO1，SCL=GPIO2）
//   3) 相机偏差做转向 PD，差速叠加到左右电机
//   4) 串口实时遥测和调参
//
// 接线：
//   MPU6050 I2C：SDA=GPIO8，SCL=GPIO10
//   视觉模块 I2C：SDA=GPIO1，SCL=GPIO2
//   TB6612：STBY=4，PWMA=5，AIN1=6，AIN2=7，PWMB=15，BIN1=16，BIN2=17
//   编码器：L_A=11，L_B=12，R_A=13，R_B=14
//
// 实测方向（当前摄像头安装方向）：
//   黑线在物理左侧时 dev > 0；右侧时 dev < 0（与 README 文字相反）。
//   turn_out > 0 表示左轮减速、右轮加速，车向左转，所以 dev 为正时
//   turn_out 为正正好是回线方向。装车后如果方向相反，发 V -1 翻转。
//
// 串口命令（115200，行尾换行；命令字母大小写均可）：
//   C 0.90 1.00   设置左/右电机补偿系数（范围 0.5~1.5）
//   S 5           覆盖自动前进目标；目标 > 0 时使能相机转向
//   Z             目标归零，停止转向（继续平衡）
//   K 0.16 0.20   设置转向 Kp / Kd
//   V 1 或 V -1   设置转向方向
//   R             打印完整状态
//
// 注意：
//   - 视觉模块必须运行带 I2C 的正式 ColorDetection.ino；串口测试版没有 I2C。
//   - 相机未找到或 I2C 连续失败时，S 会被拒绝，避免盲走。
//   - 丢线（无黑色块）时 dev/slope 都为 0，暂按居中处理；丢线策略后续再加。
//   - 转向先只用 dev，slope 暂未参与控制；弯道需要时再验证后加入。
//   - 相机在线时上电会自动进入循迹。之前用弱速度环 + WiFi 前馈，桌面日志
//     显示车只平衡不前进（WiFi 遥控版同样不能前进/后退）。本版改用
//     S3.ino 的强速度环：速度误差直接偏移角度目标，不再使用前馈。
//     老师 S3 的 target=3 按本版计数率/时间窗口换算约等于 48；实测平衡点
//     为 -4°。速度环符号修正后目标 48、偏移 ±8° 能往前走，但前后点头严重；
//     已逐级降限幅并加 Kd；加上低通滤波后，用户实测目标 24 基本不抖，
//     而 20/22 反而抖（低速静摩擦/死区），所以自动目标最终定为 24，其余保持。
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

// ---------------- 速度环参数（参考 S3.ino 的强速度环） ----------------
// 指导书的弱速度环 + WiFi 版前馈推不动车；S3.ino 的速度环强得多：
//   S3：avg=(左+右)/2 每5ms，Kp=-3.0、Ki=-0.01（误差=目标-实际）
//   本版：diff=(左+右) 每20ms，4倍频正交计数（S3 只计 A 相，计数率约2倍）
//   两边误差换算：diff ≈ -16 * error_S3
//   => 本版 Kp = 3.0/16 = 0.1875，Ki = 0.01/16 = 0.000625
//   实测目标 48、偏移 ±8° 时前后点头幅度大，Ki 先降到 0.0002 抑制积分过冲。
// 输出是角度目标偏移(°)；不再使用 WiFi 版前馈。
float speedKp = 0.1875f;
float speedKi = 0.0002f;
float speedTarget = 0.0f;  // 编码器计数/20ms，0 表示原地
float speedFilter = 0.0f;
float speedIntegral = 0.0f;
float speedOffset = 0.0f;
// 目标 48/±8° → 32/±5° → 24/±4.5° → 20/±4.0°；最终 20/22 低速反而抖，
// 24 + ±4.0° + 低通滤波实测基本不抖，最终自动目标定为 24。
const float SPEED_OFFSET_LIMIT = 4.0f;
const float SPEED_INTEGRAL_THRESHOLD = 160.0f; // 对应 S3 的 10（avg counts/5ms）

// ---------------- 角度环参数（指导书数值；平衡点按实车调整） ----------------
// 指导书：kp=25*0.6, ki=0.1, kd=1*0.6, target=-2.4
float angleKp = 15.0f;
float angleKi = 0.5f;
float angleKd = 1.2f;  // 前后点头仍明显；1.0 -> 1.2 继续增加俯仰阻尼
// 用户现场纠正：当前实际平衡点是 -4°（不是 -5°）。
float angleTarget = -4.0f;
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
float motorCompL = 0.9f;
float motorCompR = 1.00f;

// ---------------- 视觉循迹配置 ----------------
const int CAM_I2C_SDA = 1;
const int CAM_I2C_SCL = 2;
const uint8_t CAM_I2C_ADDR = 0x52;

// 转向 PD 初始值（8 位 PWM 差速量）。
// 0.25/0.30 → 0.16/0.20 → 现在 0.12/0.15，继续减小左右晃动。
// 响应已变快但左右摆头过了：保留 0.40 快滤波，转向增益从 0.16/0.20 收回一档。
// 资料最终版仍是 0.12/0.15；这里是测试版。
float turnKp = 0.13f;
float turnKd = 0.17f;
float TURN_SIGN = 1.0f;
const float TURN_LIMIT = 80.0f;

const unsigned long CAM_READ_INTERVAL_MS = 50; // 20Hz
// 全局 0.50 + 斜率提前量会到处摆头：改回“直道 0.40，偏差大/变化快时 0.55”。
// 小偏差低速滤波保证平顺；入弯偏差大时自动切快滤波，只提速真正需要的地方。
const float CAM_DEV_ALPHA = 0.40f;             // 直道/小偏差基础滤波
const float CAM_DEV_ALPHA_FAST = 0.55f;        // 大偏差/快速变化时

// ---------------- 自动循迹前进速度 ----------------
// 老师 S3.ino 的 pidSpeed.target = 3，表示 (左+右)/2 每 5ms 的计数
// （S3 只对 A 相计数，约 2 倍频）。
// 本版速度环用 (左+右) 每 20ms 的计数和，且是 4 倍频正交计数：
//   同一物理速度：3 × 2(左右) × 4(20ms/5ms) × 2(倍频) = 48
// 48/32/28 有晃动；20/22 低速反而抖；24 实测基本不抖，定为最终值。
// 验收赛道 24 能正常跑圈但偏慢；先小步提到 26 试，24 仍保留在 adaptive 备份。
const float AUTO_SPEED_TARGET = 26.0f;

// ---------------- 状态 ----------------
float angle = 0.0f;
float gyroX = 0.0f;
float gyroDFilt = 0.0f;  // 角度环 D 项用的低通角速度，抑制高频抖动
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

// 视觉状态
bool cam_online = false;      // 启动时探测到 0x52
bool cam_data_valid = false;  // 最近一次 I2C 读取成功
uint8_t cam_fail_count = 0;
int8_t cam_dev_raw = 0, cam_slope_raw = 0;
float cam_dev_filt = 0.0f, cam_slope_filt = 0.0f;
float cam_dev_d = 0.0f;       // 两次相机采样之间的偏差变化
float turn_out = 0.0f;
float turnOutFilt = 0.0f;     // 转向输出低通，平滑相机更新的阶梯
unsigned long lastCamReadMs = 0;

// 丢线保护：原先偏差/斜率较大，随后突然变成 0/0 时，短时间保持上一次转向。
bool lostHoldActive = false;
unsigned long lostHoldStartMs = 0;
float lostHoldTurn = 0.0f;
float lastValidTurn = 0.0f;
uint8_t zeroRawCount = 0;
const unsigned long LOST_HOLD_MS = 350;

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

// ---------------- 视觉模块 I2C ----------------
bool probeCamera() {
  Wire1.beginTransmission(CAM_I2C_ADDR);
  return Wire1.endTransmission() == 0;
}

bool readCamera() {
  Wire1.beginTransmission(CAM_I2C_ADDR);
  Wire1.write(0x00);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)CAM_I2C_ADDR, (uint8_t)4) < 4) return false;
  cam_dev_raw = (int8_t)Wire1.read();
  cam_slope_raw = (int8_t)Wire1.read();
  Wire1.read(); // 预留
  Wire1.read(); // 预留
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

  // 指导书用左右编码器之和；这里是 20 ms 内的计数和
  float diff = (float)(dL + dR) - speedTarget;

  // 参考 S3：速度滤波 diff_filter = diff*0.3 + diff_last*0.7
  speedFilter = diff * 0.3f + speedFilter * 0.7f;

  // 参考 S3 的积分分离：速度误差过大时衰减积分，避免饱和
  if (fabs(speedFilter) < SPEED_INTEGRAL_THRESHOLD) {
    speedIntegral += speedFilter;
  } else {
    speedIntegral *= 0.95f;
  }
  // 减小积分上限，避免起步积分饱和造成“一冲一停”
  speedIntegral = constrain(speedIntegral, -10000.0f, 10000.0f);

  // 输出是角度目标偏移(°)；不是 PWM。
  // 方向修正：本车平衡点为 -4°，目标往正方向偏才是前进。
  // 之前直接用原始输出，目标变得更负，车一直后退；这里取反。
  speedOffset = -(speedFilter * speedKp + speedIntegral * speedKi);
  speedOffset = constrain(speedOffset, -SPEED_OFFSET_LIMIT, SPEED_OFFSET_LIMIT);
}

// ---------------- 串口命令 ----------------
void printUsage() {
  Serial.println("CMD: C <L> <R> | S <target> | Z | K <Kp> <Kd> | V <1|-1> | R");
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
      if (!cam_online) {
        Serial.println("[WARN] camera offline; S rejected. Flash production ColorDetection.ino (I2C) and reset.");
        return;
      }
      if (cam_fail_count >= 20) {
        Serial.println("[WARN] camera I2C failing; S rejected. Check camera power/wiring/firmware.");
        return;
      }
      speedTarget = constrain(v, -120.0f, 120.0f);
      Serial.printf("[CMD] speedTarget=%.1f\n", speedTarget);
      if (speedTarget > 0.01f) {
        Serial.println("[WARN] line following enabled; car will move. Keep clear.");
      }
    } else {
      Serial.println("[CMD] usage: S 5");
    }
  } else if (cmd[0] == 'Z') {
    speedTarget = 0.0f;
    Serial.println("[CMD] speedTarget=0");
  } else if (cmd[0] == 'K') {
    float kp = 0.0f, kd = 0.0f;
    if (sscanf(cmd + 1, "%f %f", &kp, &kd) == 2) {
      turnKp = constrain(kp, 0.0f, 2.0f);
      turnKd = constrain(kd, 0.0f, 2.0f);
      Serial.printf("[CMD] turnKp=%.2f turnKd=%.2f\n", turnKp, turnKd);
    } else {
      Serial.println("[CMD] usage: K 0.16 0.20");
    }
  } else if (cmd[0] == 'V') {
    float s = 0.0f;
    if (sscanf(cmd + 1, "%f", &s) == 1) {
      TURN_SIGN = (s < 0.0f) ? -1.0f : 1.0f;
      Serial.printf("[CMD] TURN_SIGN=%.0f\n", TURN_SIGN);
    } else {
      Serial.println("[CMD] usage: V 1  or  V -1");
    }
  } else if (cmd[0] == 'R') {
    float ratio = (fabs(dRf) > 0.5f) ? (fabs(dLf) / fabs(dRf)) : 0.0f;
    Serial.printf("[STATE] target=%.1f compL=%.2f compR=%.2f | camOnline=%d camValid=%d dev=%d slope=%d devF=%.1f devD=%.1f | turnKp=%.2f turnKd=%.2f sign=%.0f turn=%.1f | dutyL=%d dutyR=%d dL=%.1f dR=%.1f L/R=%.2f\n",
                  speedTarget, motorCompL, motorCompR,
                  cam_online ? 1 : 0, cam_data_valid ? 1 : 0,
                  cam_dev_raw, cam_slope_raw, cam_dev_filt, cam_dev_d,
                  turnKp, turnKd, TURN_SIGN, turn_out,
                  dutyL, dutyR, dLf, dRf, ratio);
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

  // 初始化第二路 I2C，等待视觉模块就绪（视觉模块上电后约 1~2 秒才启动 I2C 从机）
  Wire1.begin(CAM_I2C_SDA, CAM_I2C_SCL);
  Serial.println("Waiting for camera (0x52) on Wire1 SDA=GPIO1 SCL=GPIO2 ...");
  unsigned long camWaitStart = millis();
  while (millis() - camWaitStart < 5000) {
    if (probeCamera()) {
      cam_online = true;
      break;
    }
    delay(100);
  }
  if (cam_online) {
    Serial.println("Camera module (0x52) found.");
    speedTarget = AUTO_SPEED_TARGET;
    Serial.printf("Auto line-follow speed target = %.1f (S overrides, Z stops)\n", speedTarget);
  } else {
    speedTarget = 0.0f;
    Serial.println("WARNING: camera (0x52) NOT found after 5s; line following disabled.");
    Serial.println("         Make sure the vision module runs production ColorDetection.ino (I2C), power and wiring are OK.");
  }

  bootMs = millis();
  lastControlUs = micros();
  lastSpeedMs = millis();

  Serial.println("balance_ok_line_follow ready");
  printUsage();
  Serial.printf("speedKp=%.4f speedKi=%.6f angleKp=%.1f angleKi=%.2f angleKd=%.2f target=%.2f\n",
                speedKp, speedKi, angleKp, angleKi, angleKd, angleTarget);
  Serial.printf("gyroBiasX=%.1f motorCompL=%.2f motorCompR=%.2f turnKp=%.2f turnKd=%.2f sign=%.0f\n",
                gyroBiasX, motorCompL, motorCompR, turnKp, turnKd, TURN_SIGN);
  if (cam_online) {
    Serial.println("Line following auto-starts after the 3s arming delay; S <target> changes speed, Z stops.");
  } else {
    Serial.println("Camera offline: S is rejected. Fix camera and reset.");
  }
}

void loop() {
  pollSerial();

  unsigned long nowUs = micros();
  if (nowUs - lastControlUs < CONTROL_PERIOD_US) return;

  float dt = (nowUs - lastControlUs) / 1e6f;
  lastControlUs = nowUs;
  dt = constrain(dt, 0.001f, 0.05f);

  // 相机读取（20Hz）
  if (cam_online && millis() - lastCamReadMs >= CAM_READ_INTERVAL_MS) {
    lastCamReadMs = millis();
    if (readCamera()) {
      cam_data_valid = true;
      cam_fail_count = 0;
      float oldDev = cam_dev_filt;
      float oldSlope = cam_slope_filt;
      float dev_diff = (float)cam_dev_raw - cam_dev_filt;
      float alpha = (fabs((float)cam_dev_raw) > 35.0f || fabs(dev_diff) > 18.0f)
                    ? CAM_DEV_ALPHA_FAST : CAM_DEV_ALPHA;
      cam_dev_filt += dev_diff * alpha;
      cam_dev_d = cam_dev_filt - oldDev;
      cam_slope_filt += ((float)cam_slope_raw - cam_slope_filt) * alpha;

      // 主控侧丢线判断：视觉无黑线时返回 dev=0, slope=0，和“居中”无法区分。
      // 只有原先偏差/斜率较大、随后突然全 0 才认为丢线，避免直道正常居中误触。
      bool rawZero = (cam_dev_raw == 0 && cam_slope_raw == 0);
      if (!rawZero) {
        zeroRawCount = 0;
        lostHoldActive = false;
      } else {
        if (zeroRawCount < 255) zeroRawCount++;
        if (!lostHoldActive && zeroRawCount == 1 &&
            (fabs(oldDev) > 40.0f || fabs(oldSlope) > 40.0f)) {
          lostHoldActive = true;
          lostHoldStartMs = millis();
          lostHoldTurn = lastValidTurn;
        }
      }
    } else {
      cam_data_valid = false;
      cam_dev_d = 0.0f;
      if (cam_fail_count < 255) cam_fail_count++;
      cam_dev_filt *= 0.9f;
      cam_slope_filt *= 0.9f;
      if (cam_fail_count == 20) {
        speedTarget = 0.0f;
        Serial.println("[CAM] I2C read failed 20 times -> speedTarget=0");
      }
    }
  }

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
  // 参考 S3 的角度 D 项滤波，抑制高 Kd 放大的陀螺高频噪声
  gyroDFilt = gyroDFilt * 0.7f + gyroX * 0.3f;

  if (!armed && (millis() - bootMs > START_DELAY_MS)) {
    armed = true;
  }

  // 倾倒保护：未起竖或倾角过大时停机并清积分
  if (!armed || fabs(angle - angleTarget) > TILT_LIMIT) {
    stopAll();
    angleIntegral = 0.0f;
    speedIntegral = 0.0f;
    speedFilter = 0.0f;
    speedOffset = 0.0f;
    gyroDFilt = 0.0f;
    turnOutFilt = 0.0f;
    lostHoldActive = false;
    lastValidTurn = 0.0f;
    zeroRawCount = 0;
    lastPosL = posL;
    lastPosR = posR;
    lastSpeedMs = millis();
    return;
  }

  updateSpeed();

  // 角度环：S3 式速度环的输出作为目标角度偏移（不再用 WiFi 前馈）
  float angleError = angle - angleTarget - speedOffset;
  if (fabs(angleError) < 0.05f) angleError = 0.0f;

  angleIntegral += angleError;
  angleIntegral = constrain(angleIntegral, -5000.0f, 5000.0f);

  float motorPwm = angleKp * angleError
                 + angleKi * angleIntegral
                 + angleKd * gyroDFilt;
  motorPwm = constrain(motorPwm, -MAX_PWM, MAX_PWM);

  // 转向 PD：dev > 0 = 黑线在车体左侧，turn_out > 0 = 左轮减速/右轮加速 = 向左回线
  turn_out = 0.0f;
  if (cam_data_valid && speedTarget > 0.01f) {
    // 大偏差增益调度测试反而增加小抖、还丢线，已撤回；回到上一版能跑到最后弯的 0.13/0.17。
    float p_term = turnKp * cam_dev_filt;
    float d_term = turnKd * cam_dev_d;
    turn_out = TURN_SIGN * (p_term + d_term);

    turn_out = constrain(turn_out, -TURN_LIMIT, TURN_LIMIT);
  } else {
    cam_dev_d = 0.0f;
  }

  // 转向输出一阶低通（200Hz 控制周期），平滑 20Hz 相机更新带来的小台阶
  // 响应提速：原 0.75/0.25（约 20ms 时间常数）改为 0.5/0.5（约 7ms）
  turnOutFilt = turnOutFilt * 0.5f + turn_out * 0.5f;

  if (lostHoldActive) {
    if (millis() - lostHoldStartMs < LOST_HOLD_MS) {
      turnOutFilt = lostHoldTurn; // 丢线瞬间保持上一次转向，争取把线找回来
    } else {
      lostHoldActive = false;
    }
  }
  turn_out = turnOutFilt;

  // 记录最近一次有效转向，供突然丢线时保持
  if (!lostHoldActive && cam_data_valid && speedTarget > 0.01f) {
    lastValidTurn = turnOutFilt;
  }

  float pwmL = motorPwm - turn_out;
  float pwmR = motorPwm + turn_out;
  pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
  pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

  // 补偿在 setMotor 内部按左右系数作用到实际 duty 上
  setMotor(0, (int)pwmL);
  setMotor(1, (int)pwmR);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.printf("angle=%6.2f spdOff=%5.2f pwm=%6.1f | dL=%5.1f dR=%5.1f | tgt=%4.1f cam=%d dev=%4d sl=%4d devF=%6.1f turn=%5.1f K=%.2f/%.2f\n",
                  angle, speedOffset, motorPwm, dLf, dRf, speedTarget,
                  cam_data_valid ? 1 : 0, cam_dev_raw, cam_slope_raw, cam_dev_filt,
                  turn_out, turnKp, turnKd);
  }
}
