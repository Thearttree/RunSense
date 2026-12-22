/*
 * RunSense · 测试 06（2026-12-22）
 * 分体布局版：大腿主控 + 大腿 MPU(0x68) + 小腿 MPU(0x69) + 大腿 OLED + 六灯（+ 足底 FSR 可选）
 *
 * 位置：
 *   大腿：ESP32-S3 主控、MPU6050 #1 (0x68, AD0→GND)、OLED (0x3C)、红/绿 LED
 *   小腿：MPU6050 #2 (0x69, AD0→3V3)
 *   足底：FSR402 + 放大模块 (AO→GPIO1) —— 阶段 3 再打开 ENABLE_FSR
 *
 * 连接：先用杜邦线，可拆。
 * 供电：测试时 USB；之后改用 4500mAh 5V 锂电池（只接 5V/VIN 或 USB，不接 3V3）。
 *
 * 分阶段开关：
 *   ENABLE_OLED 0 → 先只测双 MPU + 六灯
 *   ENABLE_OLED 1 → 接上大腿 OLED
 *   ENABLE_FSR  1 → 接上足底 FSR（需先校准 FSR_MIN / FSR_MAX）
 */

#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ===== 引脚 =====
#define I2C_SDA 8
#define I2C_SCL 9
#define FSR_PIN 1

// ===== 地址 =====
#define MPU_THIGH_ADDR 0x68   // 大腿：AD0 → GND
#define MPU_CALF_ADDR  0x69   // 小腿：AD0 → 3V3
#define OLED_ADDR      0x3C

// ===== 分阶段开关 =====
#define ENABLE_OLED 1         // 阶段 1 可先改成 0
#define ENABLE_FSR  0         // 足底 FSR 接好并校准后再改成 1

// ===== 触发阈值 =====
#define SPEED_TRIGGER 50.0f   // g/s，调大更迟钝
#define PRESS_TRIGGER 50      // 压力百分比
#define HOLD_MS       300     // 触发后保持 (ms)

// ===== 压力校准（需实测后填写）=====
#define FSR_MIN 100
#define FSR_MAX 3000

// ===== OLED =====
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool oledOk = false;

// ===== LED =====
int redPins[]   = {15, 16, 17};
int greenPins[] = {5, 6, 7};
int ledCount = 3;

// ===== 全局变量 =====
float prevAcc1 = 9.81f;
float prevAcc2 = 9.81f;
float motionSpeed = 0;
int greenBrightness = 0;
int greenDir = 1;
int redPos = 0;
unsigned long lastRedTime = 0;
unsigned long lastGreenTime = 0;
unsigned long lastLoopTime = 0;
unsigned long holdUntil = 0;
unsigned long lastPrintTime = 0;

// ===== I2C 工具 =====
bool i2cPresent(byte addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void scanI2C() {
  Serial.println("I2C scan...");
  for (byte a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.printf("  found: 0x%02X\r\n", a);
    }
  }
}

// ===== MPU6050 =====
bool mpu_init(byte addr) {
  if (!i2cPresent(addr)) return false;
  Wire.beginTransmission(addr);
  Wire.write(0x6B);   // PWR_MGMT_1
  Wire.write(0x00);   // 唤醒
  if (Wire.endTransmission() != 0) return false;
  delay(50);
  return true;
}

bool mpu_readAccel(byte addr, float &ax, float &ay, float &az) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);                     // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)6) != 6) return false;

  int16_t rx = (Wire.read() << 8) | Wire.read();
  int16_t ry = (Wire.read() << 8) | Wire.read();
  int16_t rz = (Wire.read() << 8) | Wire.read();

  ax = rx / 16384.0f * 9.81f;
  ay = ry / 16384.0f * 9.81f;
  az = rz / 16384.0f * 9.81f;
  return true;
}

float calcAngle(float acc) {
  if (acc > 9.81f) acc = 9.81f;
  if (acc < -9.81f) acc = -9.81f;
  return asin(acc / 9.81f) * 180.0f / PI;
}

// ===== 压力 =====
int readPressure() {
#if ENABLE_FSR
  int raw = analogRead(FSR_PIN);
  int pct = map(raw, FSR_MIN, FSR_MAX, 0, 100);
  pct = 100 - pct;          // 与旧版一致的反向映射；若方向不对可去掉这行
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
#else
  return 0;
#endif
}

// ===== LED =====
void setAllRed(int state) {
  for (int i = 0; i < ledCount; i++) digitalWrite(redPins[i], state);
}

void setAllGreen(int brightness) {
  for (int i = 0; i < ledCount; i++) analogWrite(greenPins[i], brightness);
}

void ledSelfTest() {
  setAllRed(HIGH);
  setAllGreen(0);
  delay(300);

  setAllRed(LOW);
  setAllGreen(200);
  delay(300);

  setAllGreen(0);
}

// ===== OLED 显示 =====
void updateDisplay(float angX1, float angX2, float speed, int press, bool ok1, bool ok2) {
  if (!oledOk) return;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // 第 1 行：大腿 / 小腿 倾角
  display.setCursor(0, 0);
  display.print("Thigh:");
  if (ok1) display.print(angX1, 1); else display.print("--");

  display.setCursor(64, 0);
  display.print("Calf:");
  if (ok2) display.print(angX2, 1); else display.print("--");

  // 第 2 行：运动变化速率
  display.setCursor(0, 16);
  display.print("Speed:");
  display.print(speed, 0);

  // 第 3 行：压力
  display.setCursor(0, 32);
  display.print("Press:");
#if ENABLE_FSR
  display.print(press);
  display.print("%");
#else
  display.print("OFF");
#endif

  // 第 4 行：压力条
  int barY = 48;
  display.drawRect(0, barY, 128, 8, SSD1306_WHITE);
#if ENABLE_FSR
  int fillWidth = press * 126 / 100;
  if (fillWidth > 0) display.fillRect(1, barY + 1, fillWidth, 6, SSD1306_WHITE);
#endif

  display.display();
}

// ===== 主程序 =====
void setup() {
  Serial.begin(115200);
  delay(1500);

  for (int i = 0; i < ledCount; i++) {
    pinMode(redPins[i], OUTPUT);
    pinMode(greenPins[i], OUTPUT);
    digitalWrite(redPins[i], LOW);
    digitalWrite(greenPins[i], LOW);
  }

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);        // 走线较长不稳时可降到 50000

  Serial.println("\n=== RunSense Test 06: distributed layout ===");
  Serial.println("Thigh: ESP32 + MPU(0x68) + OLED + 6 LEDs");
  Serial.println("Calf : MPU(0x69)");
  Serial.println("Foot : FSR402 (optional)");

  scanI2C();

  // OLED（大腿，靠近主控）
  oledOk = false;
#if ENABLE_OLED
  if (i2cPresent(OLED_ADDR)) {
    if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
      oledOk = true;
      display.clearDisplay();
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(0, 0);
      display.print("RunSense T06");
      display.display();
    }
  }
#endif

  // 两路 MPU6050
  bool ok1 = mpu_init(MPU_THIGH_ADDR);
  bool ok2 = mpu_init(MPU_CALF_ADDR);

  Serial.printf("Thigh MPU(0x68): %s\r\n", ok1 ? "OK" : "MISSING");
  Serial.printf("Calf  MPU(0x69): %s\r\n", ok2 ? "OK" : "MISSING");
  Serial.printf("OLED (0x3C): %s\r\n", oledOk ? "OK" : (ENABLE_OLED ? "MISSING" : "DISABLED"));
  Serial.printf("FSR: %s\r\n", ENABLE_FSR ? "ENABLED" : "DISABLED");

  ledSelfTest();

  if (ok1 && ok2) {
    Serial.println("READY");
  } else {
    Serial.println("WARN: one or more MPU missing (still running with available sensor)");
  }

  lastLoopTime = millis();
}

void loop() {
  float ax1, ay1, az1, ax2, ay2, az2;

  bool ok1 = mpu_readAccel(MPU_THIGH_ADDR, ax1, ay1, az1);
  bool ok2 = mpu_readAccel(MPU_CALF_ADDR,  ax2, ay2, az2);

  // 时间差
  unsigned long nowMs = millis();
  float dt = (nowMs - lastLoopTime) / 1000.0f;
  if (dt < 0.001f) dt = 0.001f;
  lastLoopTime = nowMs;

  // 运动变化速率（只对读成功的传感器计算）
  float delta = 0;
  int active = 0;
  if (ok1) {
    float acc1 = sqrt(ax1 * ax1 + ay1 * ay1 + az1 * az1);
    delta += fabs(acc1 - prevAcc1);
    prevAcc1 = acc1;
    active++;
  }
  if (ok2) {
    float acc2 = sqrt(ax2 * ax2 + ay2 * ay2 + az2 * az2);
    delta += fabs(acc2 - prevAcc2);
    prevAcc2 = acc2;
    active++;
  }
  motionSpeed = (active > 0) ? (delta / dt) : 0;

  float angX1 = ok1 ? calcAngle(ax1) : 0;
  float angX2 = ok2 ? calcAngle(ax2) : 0;
  int pressurePercent = readPressure();

  // 串口日志（限流到每 200ms 一条）
  if (millis() - lastPrintTime > 200) {
    lastPrintTime = millis();
    char pressStr[8];
#if ENABLE_FSR
    snprintf(pressStr, sizeof(pressStr), "%d%%", pressurePercent);
#else
    snprintf(pressStr, sizeof(pressStr), "OFF");
#endif
    Serial.printf("THIGH:%s X:%6.1f | CALF:%s X:%6.1f | Speed:%6.0f g/s | Press:%s\r\n",
                  ok1 ? "OK" : "ERR", angX1,
                  ok2 ? "OK" : "ERR", angX2,
                  motionSpeed, pressStr);
  }

  // OLED
  updateDisplay(angX1, angX2, motionSpeed, pressurePercent, ok1, ok2);

  // LED 反馈
  bool speedHit = motionSpeed > SPEED_TRIGGER;
  bool pressHit = false;
#if ENABLE_FSR
  pressHit = pressurePercent >= PRESS_TRIGGER;
#endif
  if (speedHit || pressHit) {
    holdUntil = millis() + HOLD_MS;
  }

  if (millis() < holdUntil) {
    setAllGreen(0);
    if (millis() - lastRedTime > 100) {
      lastRedTime = millis();
      setAllRed(LOW);
      digitalWrite(redPins[redPos], HIGH);
      redPos++;
      if (redPos >= ledCount) redPos = 0;
    }
  } else {
    setAllRed(LOW);
    if (millis() - lastGreenTime > 15) {
      lastGreenTime = millis();
      greenBrightness += greenDir * 4;
      if (greenBrightness >= 200) greenDir = -1;
      if (greenBrightness <= 0) greenDir = 1;
      setAllGreen(greenBrightness);
    }
  }

  delay(10);
}
