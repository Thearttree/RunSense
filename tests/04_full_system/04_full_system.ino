#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ===== OLED设置 =====
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ===== MPU6050地址 =====
#define MPU1_ADDR 0x68
#define MPU2_ADDR 0x69

// ===== 压力传感器 =====
#define FSR_PIN 1
#define FSR_MIN  100   // 没压力时的原始值（自己校准）
#define FSR_MAX  3000  // 按到底时的原始值（自己校准）

// ===== LED引脚 =====
int redPins[]   = {15, 16, 17};
int greenPins[] = {5, 6, 7};
int ledCount = 3;

// ===== 触发阈值（调这两个数就能改灵敏度）=====
#define SPEED_TRIGGER  50     // 运动变化速率阈值，单位 g/s，调大=更迟钝
#define PRESS_TRIGGER  50     // 压力阈值，单位 %
#define HOLD_MS        300    // 触发后保持时间(ms)，避免快动作只闪一帧

// ===== 全局变量 =====
float prevAcc1 = 0;
float prevAcc2 = 0;
float motionSpeed = 0;
int redPos = 0;
int greenBrightness = 0;
int greenDir = 1;
unsigned long lastRedTime = 0;
unsigned long lastGreenTime = 0;
int pressurePercent = 0;
unsigned long lastLoopTime = 0;
unsigned long holdUntil   = 0;

// ===== MPU6050 函数 =====
void mpu_init(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(100);
}

float mpu_readAccX(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(addr, 2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val / 16384.0 * 9.81;
}

float mpu_readAccY(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3D);
  Wire.endTransmission();
  Wire.requestFrom(addr, 2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val / 16384.0 * 9.81;
}

float mpu_readAccZ(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3F);
  Wire.endTransmission();
  Wire.requestFrom(addr, 2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val / 16384.0 * 9.81;
}

float calcAngle(float acc) {
  if (acc > 9.81) acc = 9.81;
  if (acc < -9.81) acc = -9.81;
  return asin(acc / 9.81) * 180.0 / PI;
}

// ===== 读压力并转成0-100 =====
int readPressure() {
  int raw = analogRead(FSR_PIN);
  int pct = map(raw, FSR_MIN, FSR_MAX, 0, 100);
  // 反转：不按=0，按到底=100
  pct = 100 - pct;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

// ===== 主程序 =====
void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);
  analogReadResolution(12);

  // 初始化LED
  for (int i = 0; i < ledCount; i++) {
    pinMode(redPins[i], OUTPUT);
    pinMode(greenPins[i], OUTPUT);
  }

  // 初始化OLED
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Init...");
  display.display();

  mpu_init(MPU1_ADDR);
  mpu_init(MPU2_ADDR);

  display.setCursor(0, 20);
  display.println("READY!");
  display.display();

  // 记录静止时的基准值，避免上电第一帧被误判成"快速运动"
  prevAcc1 = 9.81;
  prevAcc2 = 9.81;
  lastLoopTime = millis();

  delay(500);
}

void loop() {
  // ===== 读姿态 =====
  float ax1 = mpu_readAccX(MPU1_ADDR);
  float ay1 = mpu_readAccY(MPU1_ADDR);
  float az1 = mpu_readAccZ(MPU1_ADDR);
  
  float ax2 = mpu_readAccX(MPU2_ADDR);
  float ay2 = mpu_readAccY(MPU2_ADDR);
  float az2 = mpu_readAccZ(MPU2_ADDR);

  // 合加速度
  float acc1 = sqrt(ax1*ax1 + ay1*ay1 + az1*az1);
  float acc2 = sqrt(ax2*ax2 + ay2*ay2 + az2*az2);

  // 运动变化速率：按时间归一化，单位 g/s
  unsigned long nowMs = millis();
  float dt = (nowMs - lastLoopTime) / 1000.0;
  if (dt < 0.001) dt = 0.001;
  lastLoopTime = nowMs;

  float delta1 = fabs(acc1 - prevAcc1);
  float delta2 = fabs(acc2 - prevAcc2);
  motionSpeed = (delta1 + delta2) / dt;   // g/s，真正反映"变化快慢"
  prevAcc1 = acc1;
  prevAcc2 = acc2;

  // 角度
  float angX1 = calcAngle(ax1);
  float angX2 = calcAngle(ax2);

  // ===== 读压力 =====
  pressurePercent = readPressure();

  // ===== 串口输出 =====
  Serial.print("MPU1:");
  Serial.print(angX1, 1);
  Serial.print(" MPU2:");
  Serial.print(angX2, 1);
  Serial.print(" Speed:");
  Serial.print(motionSpeed, 0);
  Serial.print(" Pressure:");
  Serial.print(pressurePercent);
  Serial.println("%");

  // ===== OLED显示（4行）=====
  display.clearDisplay();
  display.setTextSize(1);
  
  // 第1行：两个MPU的X角度
  display.setCursor(0, 0);
  display.print("M1:");
  display.print(angX1, 1);
  display.print("  M2:");
  display.print(angX2, 1);

  // 第2行：运动速度
  display.setCursor(0, 16);
  display.print("Speed: ");
  display.print(motionSpeed, 0);

  // 第3行：压力数值
  display.setCursor(0, 32);
  display.print("Pressure: ");
  display.print(pressurePercent);
  display.print("%");

  // 第4行：进度条（小格子方式）
  int barWidth = 128;
  int barHeight = 8;
  int barY = 48;
  int fillWidth = pressurePercent * barWidth / 100;
  
  // 画边框
  display.drawRect(0, barY, barWidth, barHeight, SSD1306_WHITE);
  // 画填充
  display.fillRect(1, barY + 1, fillWidth - 1, barHeight - 2, SSD1306_WHITE);

  display.display();

  // ===== LED效果 =====
  // 两个独立条件：变化太快 或 压力≥50%，才亮红灯
  bool speedHit = motionSpeed > SPEED_TRIGGER;
  bool pressHit = pressurePercent >= PRESS_TRIGGER;

  if (speedHit || pressHit) {
    holdUntil = millis() + HOLD_MS;   // 触发后保持，避免只闪一帧
  }

  if (millis() < holdUntil) {
    setAllGreen(0);
    if (millis() - lastRedTime > 100) {
      lastRedTime = millis();
      setAllRed(0);
      digitalWrite(redPins[redPos], HIGH);
      redPos++;
      if (redPos >= ledCount) redPos = 0;
    }
  } else {
    setAllRed(0);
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