#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// ===== 接线：单 MPU6050 基准版 =====
// MPU6050（大腿 / 基准）：VCC→3V3，GND→GND，SDA→GPIO8，SCL→GPIO9，AD0→GND（地址 0x68）
// 红灯 ×3：GPIO15 / 16 / 17，每颗串限流电阻，负极→GND
// 绿灯 ×3：GPIO5 / 6 / 7，每颗串限流电阻，负极→GND
//
// ===== 三档 LED 行为 =====
// 低档（低于中档阈值）      ：红灯灭，绿灯慢呼吸（周期 2.6s）
// 中档（中档阈值 ≤ 速度 ≤ 阈值）：红灯灭，三个绿灯一起快速呼吸闪烁（周期 0.6s）
// 高档（超过阈值）          ：绿灯灭，红灯 1→2→3 流水（报警），保持 500ms
//
// 阈值学习：串口发送 s，倒计时 3 秒后运动 15 秒，取采样均值作为阈值并存入 NVS
// 未学习过阈值时，默认使用 100 度/秒

const int RED[3]   = {15, 16, 17};
const int GREEN[3] = {5, 6, 7};
constexpr uint8_t MPU_ADDR = 0x68;

// ===== 可调参数 =====
constexpr float DEFAULT_THRESHOLD_DPS = 100.0f; // 默认阈值（度/秒）
constexpr float MID_RATIO = 0.5f;               // 中档阈值 = 阈值 × 0.5
constexpr uint32_t SAMPLE_MS = 10;              // 采样间隔 10ms（100Hz）
constexpr uint32_t RED_STEP_MS = 70;            // 红灯流水步进
constexpr uint32_t ALARM_HOLD_MS = 500;         // 超过阈值后红灯保持
constexpr uint32_t MID_BREATH_MS = 600;         // 中档：三个绿灯一起快速呼吸闪烁的周期
constexpr uint32_t BREATH_MS = 2600;            // 低档：绿灯慢呼吸周期
constexpr int GREEN_MAX = 200;                  // 绿灯最大 PWM
constexpr uint32_t RECORD_MS = 15000;           // 阈值学习时长
constexpr uint32_t PRINT_MS = 250;

Preferences memory;
bool storageOK = false;
bool ready = false;
float bias[3] = {0, 0, 0};
float threshold = DEFAULT_THRESHOLD_DPS;
float midThreshold = DEFAULT_THRESHOLD_DPS * MID_RATIO;

enum Zone : uint8_t { ZONE_LOW = 0, ZONE_MID = 1, ZONE_HIGH = 2 };
Zone zone = ZONE_LOW;

float gx = 0, gy = 0, gz = 0;
float peakRate = 0;

uint32_t lastSample = 0;
uint32_t lastPrint = 0;
uint32_t alarmStart = 0;
uint32_t breathStart = 0;
uint32_t blinkStart = 0;
uint32_t lastHighTime = 0;
bool highHold = false;

// ===== 读取 MPU6050 寄存器 =====
bool readBytes(uint8_t reg, uint8_t *out, size_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, n, true) != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < n; ++i) out[i] = Wire.read();
  return true;
}

bool writeByte(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// 读取三轴角速度（±1000 度/秒量程，32.8 LSB/(度/秒)）
bool readGyro(float *v) {
  uint8_t d[6];
  if (!readBytes(0x43, d, 6)) return false;
  for (int i = 0; i < 3; ++i) {
    int16_t raw = static_cast<int16_t>(
      (uint16_t(d[2 * i]) << 8) | d[2 * i + 1]);
    v[i] = raw / 32.8f;
  }
  return true;
}

float motionValue(const float *v) {
  return fmaxf(fabsf(v[0]), fmaxf(fabsf(v[1]), fabsf(v[2])));
}

void lightsOff() {
  for (int i = 0; i < 3; ++i) {
    digitalWrite(RED[i], LOW);
    analogWrite(GREEN[i], 0);
  }
}

void stopWithError(const char *message) {
  ready = false;
  highHold = false;
  lightsOff();
  Serial.println(message);
  Serial.println("Lights OFF. Power off before checking wiring; press RESET to retry.");
}

bool initSensor() {
  uint8_t id = 0;
  if (!readBytes(0x75, &id, 1)) {
    Serial.println("ERROR: No response at address 0x68.");
    return false;
  }
  Serial.printf("WHO_AM_I=0x%02X\n", id);
  if (id != 0x68 && id != 0x70) {
    Serial.println("ERROR: Unsupported chip identity.");
    return false;
  }
  // 唤醒：PLL with X gyro
  if (!writeByte(0x6B, 0x01)) return false;
  delay(100);
  // ±1000 度/秒（FS_SEL=2），DLPF 44Hz，内部采样率 100Hz
  return writeByte(0x1B, 0x10) &&
         writeByte(0x1A, 0x03) &&
         writeByte(0x19, 0x09);
}

// 开机静止校准陀螺仪零偏
bool calibrateBias() {
  Serial.println("ZERO CALIBRATION: keep the module STILL on the table.");
  double sum[3] = {0, 0, 0};
  double sq[3] = {0, 0, 0};
  constexpr int count = 150;

  for (int n = 0; n < count; ++n) {
    float v[3];
    if (!readGyro(v)) return false;
    for (int i = 0; i < 3; ++i) {
      sum[i] += v[i];
      sq[i] += double(v[i]) * v[i];
    }
    delay(10);
  }

  for (int i = 0; i < 3; ++i) {
    bias[i] = sum[i] / count;
    double variance = sq[i] / count - double(bias[i]) * bias[i];
    if (sqrt(fmax(0.0, variance)) > 3.0 || fabsf(bias[i]) > 20.0f) {
      Serial.println("ERROR: Movement during calibration or excessive bias.");
      Serial.println("Keep it still and press RESET to retry.");
      return false;
    }
  }

  Serial.printf("Gyro bias: X=%.2f Y=%.2f Z=%.2f deg/s\n",
                bias[0], bias[1], bias[2]);
  return true;
}

// ===== 阈值管理 =====
void applyThreshold(float value) {
  threshold = value;
  midThreshold = threshold * MID_RATIO;
}

void loadThreshold() {
  storageOK = memory.begin("runsense", false);
  float saved = 0;
  if (storageOK) saved = memory.getFloat("mean-max-v1", 0);
  if (isfinite(saved) && saved > 0 && saved <= 1020) {
    applyThreshold(saved);
    Serial.printf("Loaded threshold: %.2f deg/s (mid %.2f)\n", threshold, midThreshold);
  } else {
    applyThreshold(DEFAULT_THRESHOLD_DPS);
    Serial.printf("No saved threshold; using default %.1f deg/s (mid %.1f)\n",
                  threshold, midThreshold);
  }
}

void resetThreshold() {
  applyThreshold(DEFAULT_THRESHOLD_DPS);
  if (storageOK) memory.remove("mean-max-v1");
  Serial.printf("Threshold reset to default: %.1f deg/s (mid %.1f)\n",
                threshold, midThreshold);
}

// 15 秒采样，取运动强度的平均值作为阈值
void recordThreshold() {
  lightsOff();
  Serial.println("Prepare to move. Recording starts after countdown:");
  for (int i = 3; i > 0; --i) {
    Serial.println(i);
    delay(1000);
  }
  Serial.println("RECORDING: move continuously for 15 seconds.");

  uint32_t start = millis();
  uint32_t lastProgress = start;
  uint32_t count = 0;
  uint32_t clipped = 0;
  double sum = 0;
  double axisSum[3] = {0, 0, 0};
  float maximum = 0;

  while (millis() - start < RECORD_MS) {
    float v[3];
    if (!readGyro(v)) {
      stopWithError("ERROR: Sensor read failed during recording.");
      return;
    }
    // 饱和数据不能用来建立阈值
    if (motionValue(v) >= 990.0f) ++clipped;

    for (int i = 0; i < 3; ++i) {
      v[i] -= bias[i];
      axisSum[i] += fabsf(v[i]);
    }
    float m = motionValue(v);
    sum += m;
    maximum = fmaxf(maximum, m);
    ++count;

    if (millis() - lastProgress >= 1000) {
      lastProgress = millis();
      Serial.printf("Recording: %lu / 15 s\n",
                    (unsigned long)((millis() - start) / 1000));
    }
    delay(10);
  }

  if (clipped || count < 1000) {
    Serial.println("REJECTED: range limit or too few samples. Threshold unchanged.");
    Serial.println("If movement was extremely fast, repeat more slowly: send s.");
    lastSample = millis();
    return;
  }

  float mean = sum / count;
  if (!isfinite(mean) || mean <= 0) {
    Serial.println("REJECTED: invalid mean. Send s to repeat.");
    lastSample = millis();
    return;
  }

  applyThreshold(mean);
  bool saved = storageOK &&
               memory.putFloat("mean-max-v1", threshold) == sizeof(float);

  Serial.println("========== RESULT ==========");
  Serial.printf("Samples = %lu\n", (unsigned long)count);
  Serial.printf("Mean |X| = %.3f deg/s\n", axisSum[0] / count);
  Serial.printf("Mean |Y| = %.3f deg/s\n", axisSum[1] / count);
  Serial.printf("Mean |Z| = %.3f deg/s\n", axisSum[2] / count);
  Serial.printf("Peak = %.3f deg/s\n", maximum);
  Serial.printf("MEAN / NEW THRESHOLD = %.3f deg/s\n", threshold);
  Serial.printf("MID THRESHOLD = %.3f deg/s\n", midThreshold);
  Serial.println(saved ? "SAVED: retained after power OFF."
                       : "NOT SAVED: active until power OFF only.");
  Serial.printf("For a fixed constant: const float THRESHOLD = %.3ff;\n", threshold);
  Serial.println("LOW -> green slow breathing | MID -> 3 green fast breathing blink | HIGH -> red chase");
  Serial.println("Send s to replace threshold, or d to reset default.");

  zone = ZONE_LOW;
  highHold = false;
  breathStart = millis();
  lastSample = millis();
}

// ===== 灯光渲染 =====
const char *zoneName(Zone z) {
  if (z == ZONE_HIGH) return "HIGH/RED";
  if (z == ZONE_MID) return "MID/GREEN_FAST";
  return "LOW/GREEN";
}

void setZone(Zone z, uint32_t now) {
  if (z == zone) return;
  zone = z;
  if (zone == ZONE_LOW) breathStart = now;
  else if (zone == ZONE_MID) blinkStart = now;
  else alarmStart = now;
}

void renderLights(uint32_t now) {
  if (!ready) return;

  if (zone == ZONE_HIGH) {
    // 高档：绿灯灭，红灯 1→2→3 流水
    for (int i = 0; i < 3; ++i) analogWrite(GREEN[i], 0);
    int selected = ((now - alarmStart) / RED_STEP_MS) % 3;
    for (int i = 0; i < 3; ++i) {
      digitalWrite(RED[i], i == selected ? HIGH : LOW);
    }

  } else if (zone == ZONE_MID) {
    // 中档：红灯灭，三个绿灯一起快速呼吸闪烁
    for (int i = 0; i < 3; ++i) digitalWrite(RED[i], LOW);

    uint32_t phase = (now - blinkStart) % MID_BREATH_MS;
    float brightness = 0.5f - 0.5f * cosf(2.0f * PI * phase / (float)MID_BREATH_MS);
    int duty = static_cast<int>(GREEN_MAX * brightness + 0.5f);
    for (int i = 0; i < 3; ++i) analogWrite(GREEN[i], duty);

  } else {
    // 低档：红灯灭，绿灯慢呼吸
    for (int i = 0; i < 3; ++i) digitalWrite(RED[i], LOW);

    uint32_t phase = (now - breathStart) % BREATH_MS;
    float brightness = 0;
    if (phase < 1100) {
      brightness = 0.5f - 0.5f * cosf(PI * phase / 1100.0f);
    } else if (phase < 1350) {
      brightness = 1.0f;
    } else if (phase < 2450) {
      brightness = 0.5f + 0.5f * cosf(PI * (phase - 1350) / 1100.0f);
    }

    int duty = static_cast<int>(GREEN_MAX * brightness + 0.5f);
    for (int i = 0; i < 3; ++i) analogWrite(GREEN[i], duty);
  }
}

// ===== 主程序 =====
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 3; ++i) {
    pinMode(RED[i], OUTPUT);
    digitalWrite(RED[i], LOW);
    pinMode(GREEN[i], OUTPUT);
    analogWrite(GREEN[i], 0);
  }

  delay(1200);

  Serial.println();
  Serial.println("RunSense: 3-zone LED + learned gyro threshold (1x MPU6050)");
  Serial.println("Keep the sensor STILL during startup.");

  if (!Wire.begin(8, 9, 100000)) {
    stopWithError("ERROR: Could not initialize I2C.");
    return;
  }
  Wire.setTimeOut(30);

  if (!initSensor()) {
    stopWithError("ERROR: Sensor initialization failed.");
    return;
  }

  if (!calibrateBias()) {
    stopWithError("ERROR: Calibration failed.");
    return;
  }

  loadThreshold();
  ready = true;
  breathStart = millis();
  blinkStart = breathStart;
  alarmStart = breathStart;
  zone = ZONE_LOW;
  highHold = false;
  lastSample = millis();

  Serial.printf("READY. Threshold=%.2f deg/s | MID=%.2f deg/s\n",
                threshold, midThreshold);
  Serial.println("LOW: green slow breathing | MID: 3 green fast blink | HIGH: red chase");
  Serial.println("Send s to learn a new threshold (15s), d to reset default.");
}

void loop() {
  uint32_t now = millis();

  if (!ready) {
    if (now - lastPrint >= 2000) {
      lastPrint = now;
      Serial.println("NOT READY: lights OFF. Check wiring and press RESET.");
    }
    delay(2);
    return;
  }

  // ===== 串口指令 =====
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 's' || cmd == 'S') {
      while (Serial.available()) Serial.read();
      recordThreshold();
      while (Serial.available()) Serial.read();
      if (!ready) return;
      now = millis();
    } else if (cmd == 'd' || cmd == 'D') {
      while (Serial.available()) Serial.read();
      resetThreshold();
      now = millis();
    }
  }

  // ===== 每 10ms 采样一次陀螺仪 =====
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;

    float rates[3];
    if (!readGyro(rates)) {
      stopWithError("ERROR: Sensor read failed.");
      return;
    }

    float v[3] = {
      rates[0] - bias[0],
      rates[1] - bias[1],
      rates[2] - bias[2]
    };
    gx = v[0];
    gy = v[1];
    gz = v[2];
    peakRate = motionValue(v);

    // 超过阈值：进入红灯档并保持 500ms
    if (threshold > 0 && peakRate > threshold) {
      if (!highHold) {
        highHold = true;
        alarmStart = now;
      }
      lastHighTime = now;
      setZone(ZONE_HIGH, now);

    } else {
      if (highHold && now - lastHighTime >= ALARM_HOLD_MS) {
        highHold = false;
      }

      if (highHold) {
        setZone(ZONE_HIGH, now);
      } else if (threshold > 0 && peakRate >= midThreshold) {
        setZone(ZONE_MID, now);
      } else {
        setZone(ZONE_LOW, now);
      }
    }
  }

  renderLights(now);

  // ===== 串口状态输出 =====
  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    Serial.printf("NOW=%.1f | TH=%.1f MID=%.1f deg/s | %s\n",
                  peakRate, threshold, midThreshold, zoneName(zone));
  }

  delay(1);
}
