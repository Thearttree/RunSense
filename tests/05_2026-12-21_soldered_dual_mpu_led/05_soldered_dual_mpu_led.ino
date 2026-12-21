/*
 * RunSense · 测试 05（2026-12-21）
 * 焊接重连版：双 MPU6050（大腿 0x68 / 小腿 0x69）+ 六颗 LED
 * 本阶段不接 OLED 和 FSR。
 *
 * 接线：
 *   MPU 大腿：VCC→3V3, GND→GND, SDA→GPIO8, SCL→GPIO9, AD0→GND
 *   MPU 小腿：VCC→3V3, GND→GND, SDA→GPIO8, SCL→GPIO9, AD0→3V3
 *   红 LED：GPIO15/16/17 → 220Ω → LED+，LED- → GND
 *   绿 LED：GPIO5/6/7   → 220Ω → LED+，LED- → GND
 *
 * 测试内容：
 *   1. 上电扫描 I2C，确认 0x68 和 0x69 都在
 *   2. LED 自检：红灯全亮 0.3s → 绿灯全亮 0.3s → 灭
 *   3. 串口输出两路姿态角与运动速率
 *   4. 静止绿灯呼吸；快速甩动红灯流水
 */

#include <Wire.h>
#include <math.h>

// ===== I2C =====
#define I2C_SDA 8
#define I2C_SCL 9

// ===== MPU6050 地址 =====
#define MPU_THIGH_ADDR 0x68   // 大腿：AD0 接 GND
#define MPU_CALF_ADDR  0x69   // 小腿：AD0 接 3V3

// ===== LED =====
int redPins[]   = {15, 16, 17};
int greenPins[] = {5, 6, 7};
int ledCount = 3;

// ===== 阈值 =====
#define SPEED_TRIGGER 50.0f   // g/s，调大 = 更迟钝
#define HOLD_MS       300     // 触发后保持时间 (ms)

// ===== 全局变量 =====
float prevAcc1 = 9.81f;
float prevAcc2 = 9.81f;
float motionSpeed = 0;
int redPos = 0;
int greenBrightness = 0;
int greenDir = 1;
unsigned long lastRedTime = 0;
unsigned long lastGreenTime = 0;
unsigned long lastLoopTime = 0;
unsigned long holdUntil = 0;
unsigned long lastErrTime = 0;

// ===== 初始化 =====
bool mpu_init(byte addr) {
  Wire.beginTransmission(addr);
  if (Wire.endTransmission() != 0) return false;   // 无应答：不存在

  Wire.beginTransmission(addr);
  Wire.write(0x6B);   // PWR_MGMT_1
  Wire.write(0x00);   // 唤醒
  if (Wire.endTransmission() != 0) return false;

  delay(50);
  return true;
}

// ===== 一次突发读取三轴加速度（g）=====
bool mpu_readAccel(byte addr, float &ax, float &ay, float &az) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);                       // ACCEL_XOUT_H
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

// ===== I2C 扫描 =====
void scanI2C() {
  Serial.println("I2C scan...");
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found: 0x%02X\r\n", a);
    }
  }
}

// ===== LED 自检 =====
void ledSelfTest() {
  setAllRed(HIGH);
  setAllGreen(0);
  delay(300);

  setAllRed(LOW);
  setAllGreen(200);
  delay(300);

  setAllGreen(0);
}

void setup() {
  Serial.begin(115200);
  delay(1500);                 // 等串口监视器连上

  for (int i = 0; i < ledCount; i++) {
    pinMode(redPins[i], OUTPUT);
    pinMode(greenPins[i], OUTPUT);
    digitalWrite(redPins[i], LOW);
    digitalWrite(greenPins[i], LOW);
  }

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  Serial.println("\n=== RunSense Test 05: soldered dual MPU + 6 LED ===");

  scanI2C();

  bool ok1 = mpu_init(MPU_THIGH_ADDR);
  bool ok2 = mpu_init(MPU_CALF_ADDR);

  Serial.printf("Thigh(0x68): %s\r\n", ok1 ? "OK" : "MISSING");
  Serial.printf("Calf (0x69): %s\r\n", ok2 ? "OK" : "MISSING");

  ledSelfTest();

  if (ok1 && ok2) {
    Serial.println("READY");
  } else {
    Serial.println("ERROR: MPU missing, check wiring / AD0 / solder joints");
  }

  lastLoopTime = millis();
}

void loop() {
  float ax1, ay1, az1, ax2, ay2, az2;

  bool ok1 = mpu_readAccel(MPU_THIGH_ADDR, ax1, ay1, az1);
  bool ok2 = mpu_readAccel(MPU_CALF_ADDR,  ax2, ay2, az2);

  if (!ok1 || !ok2) {
    setAllRed(LOW);
    setAllGreen(0);
    if (millis() - lastErrTime > 500) {
      lastErrTime = millis();
      Serial.printf("READ FAIL: thigh=%s calf=%s\r\n",
                    ok1 ? "ok" : "ERR", ok2 ? "ok" : "ERR");
    }
    delay(20);
    return;
  }

  float acc1 = sqrt(ax1 * ax1 + ay1 * ay1 + az1 * az1);
  float acc2 = sqrt(ax2 * ax2 + ay2 * ay2 + az2 * az2);

  // 运动变化速率：按时间归一化，单位 g/s
  unsigned long nowMs = millis();
  float dt = (nowMs - lastLoopTime) / 1000.0f;
  if (dt < 0.001f) dt = 0.001f;
  lastLoopTime = nowMs;

  motionSpeed = (fabs(acc1 - prevAcc1) + fabs(acc2 - prevAcc2)) / dt;
  prevAcc1 = acc1;
  prevAcc2 = acc2;

  float angX1 = calcAngle(ax1);
  float angY1 = calcAngle(ay1);
  float angX2 = calcAngle(ax2);
  float angY2 = calcAngle(ay2);

  Serial.printf("THIGH X:%6.1f Y:%6.1f | CALF X:%6.1f Y:%6.1f | Speed:%6.0f g/s\r\n",
                angX1, angY1, angX2, angY2, motionSpeed);

  // ===== LED 反馈：快速运动才亮红灯，否则绿灯呼吸 =====
  if (motionSpeed > SPEED_TRIGGER) {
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

void setAllRed(int state) {
  for (int i = 0; i < ledCount; i++) {
    digitalWrite(redPins[i], state);
  }
}

void setAllGreen(int brightness) {
  for (int i = 0; i < ledCount; i++) {
    analogWrite(greenPins[i], brightness);
  }
}
