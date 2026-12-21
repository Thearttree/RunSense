#include <Wire.h>
#include <math.h>

#define MPU1_ADDR 0x68
#define MPU2_ADDR 0x69

// 初始化MPU6050
void mpu_init(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x00);  // 唤醒
  Wire.endTransmission();
  delay(100);
  
  Wire.beginTransmission(addr);
  Wire.write(0x1C);  // ACCEL_CONFIG
  Wire.write(0x00);  // ±2g
  Wire.endTransmission();
}

// 读加速度，返回g值
float mpu_readAccelX(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  Wire.endTransmission();
  Wire.requestFrom(addr, 2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val / 16384.0;  // ±2g范围
}

float mpu_readAccelY(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3D);  // ACCEL_YOUT_H
  Wire.endTransmission();
  Wire.requestFrom(addr, 2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val / 16384.0;
}

float mpu_readAccelZ(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3F);  // ACCEL_ZOUT_H
  Wire.endTransmission();
  Wire.requestFrom(addr, 2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val / 16384.0;
}

// 计算倾斜角度（度）
float calcAngle(float acc) {
  if (acc > 1.0) acc = 1.0;
  if (acc < -1.0) acc = -1.0;
  return asin(acc) * 180.0 / PI;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);
  delay(1000);
  
  Serial.println("===== 双MPU6050 原始I2C读取 =====");
  
  mpu_init(MPU1_ADDR);
  Serial.println("MPU1 初始化完成");
  
  mpu_init(MPU2_ADDR);
  Serial.println("MPU2 初始化完成");
  
  Serial.println("就绪!");
  delay(500);
}

void loop() {
  float ax1 = mpu_readAccelX(MPU1_ADDR);
  float ay1 = mpu_readAccelY(MPU1_ADDR);
  float az1 = mpu_readAccelZ(MPU1_ADDR);
  
  float ax2 = mpu_readAccelX(MPU2_ADDR);
  float ay2 = mpu_readAccelY(MPU2_ADDR);
  float az2 = mpu_readAccelZ(MPU2_ADDR);
  
  float angX1 = calcAngle(ax1);
  float angY1 = calcAngle(ay1);
  float angX2 = calcAngle(ax2);
  float angY2 = calcAngle(ay2);
  
  Serial.print("MPU1: X=");
  Serial.print(angX1, 1);
  Serial.print("  Y=");
  Serial.print(angY1, 1);
  Serial.print("  |  MPU2: X=");
  Serial.print(angX2, 1);
  Serial.print(" Y=");
  Serial.print(angY2, 1);
  Serial.println(" deg");
  
  delay(100);
}