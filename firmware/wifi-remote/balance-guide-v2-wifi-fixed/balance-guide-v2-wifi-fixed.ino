// ============================================================
// 平衡小车 · 手机热点遥控（强速度环修正版）
// 基础：课程提供的 WiFi 遥控示例（本版为平衡车适配后的修正版）
//
// 相对原 WiFi 版的修改（依据最终循迹版实测）：
//   1) 平衡点 angleTarget：0.0° -> -4.0°（当前实测平衡点）
//   2) 速度环换成 S3 式强环（Kp=0.1875, Ki=0.0002）
//      速度环输出取反（正目标 = 前进），限幅 ±4.0°
//      去掉原来的 WiFi 前馈 speedFF（弱环 + 前馈推不动车）
//   3) REMOTE_SPEED 先设 24（20/22 低速反而抖，24 最顺）
//   4) 静止摆动调不稳后，角度环恢复 balance-ok 原始参数：
//      angleKi=0.5、angleKd=0.6、D 项直接用 gyroX（不做低通）
//
// 网页只改 remoteSpeed / remoteSteer：
//   前进/后退 -> speedTarget（已按当前安装方向修正）
//   左/右转   -> 左右轮差速
// 平衡环仍在本地 200Hz，不受 Wi-Fi 抖动影响。
// 视觉模块 5V 已拔掉，本版不使用摄像头。
// ============================================================

#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

// ---------------- 引脚 ----------------
const int SDA_PIN = 8;
const int SCL_PIN = 10;

const int STBY = 4;
const int PWMA = 5, AIN1 = 6, AIN2 = 7;    // 左电机
const int PWMB = 15, BIN1 = 16, BIN2 = 17; // 右电机

const int L_A = 11, L_B = 12; // 左编码器
const int R_A = 13, R_B = 14; // 右编码器

const uint8_t MPU = 0x68;
const float GYRO_SCALE = 131.0f; // ±250 dps

// ---------------- 速度环（S3 式强速度环 + 方向修正） ----------------
// 原 WiFi 版是弱速度环 + 负前馈：能转向但前进/后退没反应。
// 现改用最终循迹版验证过的强速度环；正目标时 speedOffset 为正，
// 让角度目标从 -4° 往正方向偏（本车实测这个方向才是前进）。
float speedKp = 0.1875f;
float speedKi = 0.0002f;
float speedTarget = 0.0f;   // 由遥控目标缓变写入
float speedFilter = 0.0f;
float speedIntegral = 0.0f;
float speedOffset = 0.0f;
const float SPEED_OFFSET_LIMIT = 4.0f;
const float SPEED_INTEGRAL_THRESHOLD = 160.0f; // 对应 S3 的 10（avg counts/5ms）

// ---------------- 角度环 ----------------
float angleKp = 15.0f;
float angleKi = 0.5f;
float angleKd = 0.6f;   // 恢复 balance-ok 原始值；1.2 + D 低通在静止时相位滞后导致摆动
float angleTarget = -4.0f;  // 实测平衡点；换车/拆 MPU 后重新读 angle
float angleIntegral = 0.0f;

// ---------------- 滤波与安全 ----------------
const float COMP_ALPHA = 0.98f;
const float TILT_LIMIT = 30.0f;
const unsigned long START_DELAY_MS = 3000;
const unsigned long CONTROL_PERIOD_US = 5000; // 200 Hz
const unsigned long SPEED_PERIOD_MS = 20;     // 50 Hz

// ---------------- 电机 ----------------
const int MAX_PWM = 255;
const int MOTOR_DEADZONE = 10;  // ★ 低速不转/啸叫时调
const int MOTOR_MIN_PWM = 28;   // ★ 刚能起步的占空比
const int MOTOR_SIGN_L = 1;     // ★ 左轮方向反了改 -1
const int MOTOR_SIGN_R = 1;     // ★ 右轮方向反了改 -1
// 与最终循迹版一致的左右电机补偿：这辆车左轮偏快，所以左 0.90 / 右 1.00。
// WiFi 原版没有这两个系数，左右轮速不一致会让车在直行时来回扭。
float motorCompL = 0.90f;
float motorCompR = 1.00f;

// ---------------- Wi-Fi（手机热点） ----------------
const char* WIFI_SSID = "YOUR_WIFI_SSID";   // ★ 改成你的手机热点名（建议英文）
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD"; // ★ 改成你的热点密码
const int REMOTE_SPEED = 24;            // ★ 先 24；20/22 低速反而抖，30 可能晃
const int REMOTE_STEER = 40;            // ★ 原地转向差速，先 30~40
const unsigned long LINK_TIMEOUT_MS = 800;
const unsigned long REVERSE_HOLD_MS = 300; // 前进/后退换向：先停稳再反向

WebServer server(80);

volatile int remoteSpeed = 0;   // 计数/20ms
volatile int remoteSteer = 0;   // PWM 差速
volatile unsigned long lastCmdMs = 0;

// ---------------- 状态 ----------------
float angle = 0.0f;
float gyroX = 0.0f;
float gyroBiasX = 0.0f;
bool angleReady = false;

volatile long posL = 0, posR = 0;
volatile uint8_t prevL = 0, prevR = 0;
long lastPosL = 0, lastPosR = 0;
float dLf = 0.0f, dRf = 0.0f; // 20ms 编码器计数低通（串口诊断用）

unsigned long lastControlUs = 0;
unsigned long lastSpeedMs = 0;
unsigned long bootMs = 0;
bool armed = false;

int16_t rawAy = 0, rawAz = 0, rawGx = 0;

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
  wr(0x6B, 0x00);
  delay(50);
  wr(0x1B, 0x00); // ±250 dps
  wr(0x1C, 0x00); // ±2 g
  wr(0x1A, 0x03); // DLPF
  delay(50);
}

void calibrateGyro() {
  long sum = 0;
  int n = 0;
  for (int i = 0; i < 500; i++) {
    uint8_t b[2];
    if (rd(0x43, b, 2)) {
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
    return;
  }

  int duty = map(mag, MOTOR_DEADZONE, MAX_PWM, MOTOR_MIN_PWM, MAX_PWM);
  duty = constrain(duty, 0, MAX_PWM);
  float comp = (side == 0) ? motorCompL : motorCompR;
  duty = (int)((float)duty * comp + 0.5f);
  duty = constrain(duty, 0, MAX_PWM);

  if (out > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  ledcWrite(side, duty);
}

// ---------------- 速度 ----------------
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
  dLf = dLf * 0.95f + (float)dL * 0.05f;
  dRf = dRf * 0.95f + (float)dR * 0.05f;

  float diff = (float)(dL + dR) - speedTarget;
  speedFilter = diff * 0.3f + speedFilter * 0.7f;

  // 目标为 0 时完全旁路强速度环，只保留角度环平衡。
  // 之前用 |speedFilter|<3 的门限，但原地摆动时轮子跟着动（dL/dR 可到 5），
  // 门限不满足，强速度环仍参与并把摆动越推越大。原始 balance-ok 的
  // 弱速度环在目标 0 时几乎不起作用，所以静止很稳。
  if (fabs(speedTarget) < 0.01f) {
    speedFilter = 0.0f;
    speedIntegral = 0.0f;
    speedOffset = 0.0f;
    return;
  }

  // 参考 S3 的积分分离：速度误差过大时衰减积分，避免饱和
  if (fabs(speedFilter) < SPEED_INTEGRAL_THRESHOLD) {
    speedIntegral += speedFilter;
  } else {
    speedIntegral *= 0.95f;
  }
  speedIntegral = constrain(speedIntegral, -10000.0f, 10000.0f);

  // 关键方向修正：本车正目标要让目标角度往正方向偏，才是前进
  speedOffset = -(speedFilter * speedKp + speedIntegral * speedKi);
  speedOffset = constrain(speedOffset, -SPEED_OFFSET_LIMIT, SPEED_OFFSET_LIMIT);
}

// ---------------- 网页 ----------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;overflow:hidden;touch-action:none;user-select:none}
.pad{height:100%;display:grid;grid-template-columns:repeat(3,1fr);grid-template-rows:repeat(3,1fr);gap:12px;padding:12px;box-sizing:border-box}
button{font-size:28px;border:1px solid #555;border-radius:16px;background:#222;color:#fff;touch-action:none}
button:active{background:#2a7}
</style></head><body>
<div class="pad">
<div></div><button data-m="f">▲</button><div></div>
<button data-m="l">◀</button><button data-m="s">■</button><button data-m="r">▶</button>
<div></div><button data-m="b">▼</button><div></div>
</div>
<script>
// 按住时每 200ms 重发一次；否则主控 800ms 收不到命令就会自动停下，
// 表现就是“按着只动一下/一冲一停”。
var held = null, timer = null;
function send(m){fetch('/cmd?m='+m,{cache:'no-store'}).catch(function(){});}
function start(m){
  held = m;
  if (timer) { clearInterval(timer); timer = null; }
  send(m);
  timer = setInterval(function(){ if (held) send(held); }, 200);
}
function stop(){
  held = null;
  if (timer) { clearInterval(timer); timer = null; }
  send('s');
}
document.querySelectorAll('button[data-m]').forEach(function(b){
  b.addEventListener('pointerdown',function(e){e.preventDefault();start(b.dataset.m);});
  b.addEventListener('pointerup',function(e){e.preventDefault();stop();});
  b.addEventListener('pointercancel',stop);
  b.addEventListener('pointerleave',function(){ if (held === b.dataset.m) stop(); });
});
document.addEventListener('visibilitychange',function(){if(document.hidden)stop();});
window.addEventListener('blur',stop);
</script>
</body></html>
)rawliteral";

void wifiTask(void *pv) {
  for (;;) {
    server.handleClient();
    delay(2);
  }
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

  // 8 位 PWM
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

  // ---------------- Wi-Fi 连手机热点 ----------------
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(300);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nWiFi IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWiFi connect failed");
  }

  if (MDNS.begin("balancecar")) {
    MDNS.addService("http", "tcp", 80);
  }

  server.on("/", []() {
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/cmd", []() {
    String m = server.arg("m");
    if (m == "f")      { remoteSpeed =  REMOTE_SPEED; remoteSteer = 0; }
    else if (m == "b") { remoteSpeed = -REMOTE_SPEED; remoteSteer = 0; }
    else if (m == "l") { remoteSpeed = 0; remoteSteer = -REMOTE_STEER; }
    else if (m == "r") { remoteSpeed = 0; remoteSteer =  REMOTE_STEER; }
    else               { remoteSpeed = 0; remoteSteer = 0; }
    lastCmdMs = millis();
    server.send(200, "text/plain", "ok");
  });

  server.begin();
  xTaskCreatePinnedToCore(wifiTask, "wifi", 8192, NULL, 1, NULL, 0);

  // 起竖等待从 Wi-Fi 连接完成后开始
  bootMs = millis();
  lastControlUs = micros();
  lastSpeedMs = millis();
  lastCmdMs = millis();

  Serial.println("balance_guide_v2_wifi ready");
  Serial.printf("angleTarget=%.2f angleKp=%.1f angleKd=%.2f speedKp=%.4f\n",
                angleTarget, angleKp, angleKd, speedKp);
}

void loop() {
  unsigned long nowUs = micros();
  if (nowUs - lastControlUs < CONTROL_PERIOD_US) return;

  float dt = (nowUs - lastControlUs) / 1e6f;
  lastControlUs = nowUs;
  dt = constrain(dt, 0.001f, 0.05f);

  if (!readMPU()) {
    stopAll();
    return;
  }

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
  }

  if (!armed || fabs(angle - angleTarget) > TILT_LIMIT) {
    stopAll();
    angleIntegral = 0.0f;
    speedIntegral = 0.0f;
    speedFilter = 0.0f;
    speedOffset = 0.0f;
    lastPosL = posL;
    lastPosR = posR;
    lastSpeedMs = millis();
    return;
  }

  // 800ms 没收到命令：停走，但继续平衡
  if (millis() - lastCmdMs > LINK_TIMEOUT_MS) {
    remoteSpeed = 0;
    remoteSteer = 0;
  }

  // 目标速度缓变 + 换向软启动：
  // 前进/后退切换时先减速到 0，停稳约 300ms，再往反方向加速；
  // 否则带着惯性直接反向，车身会前后点头。
  static float cmdSpeed = 0.0f;
  static bool waitingReverse = false;
  static unsigned long reverseHoldStart = 0;
  float targetSpeed = (float)remoteSpeed;

  if (waitingReverse) {
    targetSpeed = 0.0f;
    if (fabs(cmdSpeed) < 0.01f) {
      cmdSpeed = 0.0f;
      if (reverseHoldStart == 0) reverseHoldStart = millis();
      if (millis() - reverseHoldStart >= REVERSE_HOLD_MS) {
        waitingReverse = false;
        reverseHoldStart = 0;
      }
    }
  } else if (remoteSpeed != 0 && fabs(cmdSpeed) > 0.01f &&
             ((remoteSpeed > 0) != (cmdSpeed > 0))) {
    // 请求反向：先只减速到 0，不直接越过 0
    waitingReverse = true;
    reverseHoldStart = 0;
    targetSpeed = 0.0f;
  }

  if (cmdSpeed < targetSpeed)      cmdSpeed = min(targetSpeed, cmdSpeed + 1.0f);
  else if (cmdSpeed > targetSpeed) cmdSpeed = max(targetSpeed, cmdSpeed - 1.0f);
  speedTarget = cmdSpeed;

  updateSpeed();

  // 速度环输出直接作为角度目标偏移（不再使用 WiFi 前馈）
  float angleError = angle - angleTarget - speedOffset;
  if (fabs(angleError) < 0.05f) angleError = 0.0f;

  angleIntegral += angleError;
  angleIntegral = constrain(angleIntegral, -5000.0f, 5000.0f);

  float motorPwm = angleKp * angleError
                 + angleKi * angleIntegral
                 + angleKd * gyroX;
  motorPwm = constrain(motorPwm, -MAX_PWM, MAX_PWM);

  // 转向差速：steer>0 时左轮加速、右轮减速，车向右转
  int steer = remoteSteer;
  int pwmL = (int)motorPwm + steer;
  int pwmR = (int)motorPwm - steer;
  pwmL = constrain(pwmL, -MAX_PWM, MAX_PWM);
  pwmR = constrain(pwmR, -MAX_PWM, MAX_PWM);

  setMotor(0, pwmL);
  setMotor(1, pwmR);

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.printf("angle=%7.2f cmd=%5.1f off=%6.2f pwm=%6.1f steer=%4d L=%4d R=%4d dL=%5.1f dR=%5.1f\n",
                  angle, cmdSpeed, speedOffset, motorPwm, steer, pwmL, pwmR, dLf, dRf);
  }
}
