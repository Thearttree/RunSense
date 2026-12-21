#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

#define MPU1_ADDR 0x68
#define MPU2_ADDR 0x69

int redPins[]   = {15, 16, 17};
int greenPins[] = {5, 6, 7};
int ledCount = 3;

float prevAcc1 = 0;
float prevAcc2 = 0;
float motionSpeed = 0;
int redPos = 0;
int greenBrightness = 0;
int greenDir = 1;
unsigned long lastRedTime = 0;
unsigned long lastGreenTime = 0;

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

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);

  for (int i = 0; i < ledCount; i++) {
    pinMode(redPins[i], OUTPUT);
    pinMode(greenPins[i], OUTPUT);
  }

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
  delay(500);
}

void loop() {
  float ax1 = mpu_readAccX(MPU1_ADDR);
  float ay1 = mpu_readAccY(MPU1_ADDR);
  float az1 = mpu_readAccZ(MPU1_ADDR);
  
  float ax2 = mpu_readAccX(MPU2_ADDR);
  float ay2 = mpu_readAccY(MPU2_ADDR);
  float az2 = mpu_readAccZ(MPU2_ADDR);

  float acc1 = sqrt(ax1*ax1 + ay1*ay1 + az1*az1);
  float acc2 = sqrt(ax2*ax2 + ay2*ay2 + az2*az2);

  float delta1 = abs(acc1 - prevAcc1);
  float delta2 = abs(acc2 - prevAcc2);
  motionSpeed = (delta1 + delta2) * 50;
  prevAcc1 = acc1;
  prevAcc2 = acc2;

  float angX1 = calcAngle(ax1);
  float angY1 = calcAngle(ay1);
  float angX2 = calcAngle(ax2);
  float angY2 = calcAngle(ay2);

  Serial.print("MPU1 X=");
  Serial.print(angX1, 1);
  Serial.print(" Y=");
  Serial.print(angY1, 1);
  Serial.print(" | MPU2 X=");
  Serial.print(angX2, 1);
  Serial.print(" Y=");
  Serial.print(angY2, 1);
  Serial.print(" | S=");
  Serial.println(motionSpeed, 0);

  display.clearDisplay();
  display.setTextSize(1);
  
  display.setCursor(0, 0);
  display.print("MPU1: X=");
  display.print(angX1, 1);
  display.print(" Y=");
  display.print(angY1, 1);

  display.setCursor(0, 16);
  display.print("MPU2: X=");
  display.print(angX2, 1);
  display.print(" Y=");
  display.print(angY2, 1);

  display.setCursor(0, 32);
  display.print("Speed: ");
  display.print(motionSpeed, 0);

  display.setCursor(0, 48);
  if (motionSpeed > 80) display.print("Fast!");
  else if (motionSpeed > 30) display.print("Normal");
  else display.print("Slow");

  display.display();

  if (motionSpeed > 40) {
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