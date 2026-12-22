#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// COM口；USB CDC On Boot=Disabled；串口监视器115200。
// MPU: VCC=3V3, GND=GND, AD0=GND, SDA=GPIO8, SCL=GPIO9。
// 每颗LED需要自己的限流电阻，LED负极接GND。
const int RED[3] = {15, 16, 17};
const int GREEN[3] = {5, 6, 7};
constexpr uint8_t ADDR = 0x68;
constexpr uint32_t RECORD_MS = 15000;
// 绿灯每颗呼吸1秒，三颗依次循环共3秒；红灯同步每1秒呼吸一次。
constexpr uint32_t BREATH_MS = 1000;
constexpr int MAX_BRIGHTNESS = 200;
enum { LIGHTS_OFF, GREEN_SEQUENCE, RED_SYNC };

Preferences memory;
bool storageOK = false, ready = false;
uint8_t lightMode = LIGHTS_OFF;
float bias[3] = {0, 0, 0};
float threshold = 0;
uint32_t modeStart = 0, lastRead = 0, lastPrint = 0;

bool readBytes(uint8_t reg, uint8_t *out, size_t n) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR, n, true) != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < n; ++i) out[i] = Wire.read();
  return true;
}

bool writeByte(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readGyro(float *v) {
  uint8_t d[6];
  if (!readBytes(0x43, d, 6)) return false;
  for (int i = 0; i < 3; ++i) {
    int16_t raw = static_cast<int16_t>(
      (uint16_t(d[2 * i]) << 8) | d[2 * i + 1]);
    v[i] = raw / 32.8f;  // ±1000度/秒量程
  }
  return true;
}

float motionValue(const float *v) {
  return fmaxf(fabsf(v[0]), fmaxf(fabsf(v[1]), fabsf(v[2])));
}

void lightsOff() {
  lightMode = LIGHTS_OFF;
  for (int i = 0; i < 3; ++i) {
    analogWrite(RED[i], 0);
    analogWrite(GREEN[i], 0);
  }
}

// 每1秒：前0.5秒由暗到亮，后0.5秒由亮到暗。
int breathingDuty(uint32_t phase) {
  float brightness = 0.5f -
    0.5f * cosf(2.0f * PI * float(phase) / float(BREATH_MS));
  return int(MAX_BRIGHTNESS * brightness + 0.5f);
}

void selectLightMode(uint8_t next, uint32_t now) {
  if (next != lightMode) {
    lightMode = next;
    modeStart = now;  // 切换状态时从新呼吸周期的暗处开始。
  }
}

void renderLights(uint32_t now) {
  if (lightMode == LIGHTS_OFF) {
    lightsOff();
    return;
  }
  uint32_t elapsed = now - modeStart;
  int duty = breathingDuty(elapsed % BREATH_MS);
  int selected = (elapsed / BREATH_MS) % 3;
  for (int i = 0; i < 3; ++i) {
    analogWrite(RED[i], lightMode == RED_SYNC ? duty : 0);
    analogWrite(GREEN[i],
      lightMode == GREEN_SEQUENCE && i == selected ? duty : 0);
  }
}

const char *lightLabel() {
  if (lightMode == RED_SYNC) return "RED_SYNC";
  if (lightMode == GREEN_SEQUENCE) return "GREEN_SEQUENCE";
  return "OFF";
}

void sensorError() {
  ready = false;
  lightsOff();
  Serial.println("ERROR: sensor unavailable. Lights OFF.");
  Serial.println("Power OFF before checking wiring; then restart.");
}

bool initSensor() {
  uint8_t id = 0;
  if (!readBytes(0x75, &id, 1)) return false;
  Serial.printf("WHO_AM_I=0x%02X\n", id);
  if (id != 0x68 && id != 0x70) return false;
  if (!writeByte(0x6B, 0x01)) return false;
  delay(100);
  // 量程±1000度/秒，低通滤波，内部采样率100Hz。
  return writeByte(0x1B, 0x10) && writeByte(0x1A, 0x03)
      && writeByte(0x19, 0x09);
}

bool calibrateBias() {
  Serial.println("ZERO CALIBRATION: keep STILL on the table.");
  double sum[3] = {0, 0, 0}, sq[3] = {0, 0, 0};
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
    if (sqrt(fmax(0.0, variance)) > 3 || fabsf(bias[i]) > 20) {
      Serial.println("ZERO FAILED: keep STILL, then press RESET.");
      return false;
    }
  }
  return true;
}

void recordThreshold() {
  lightsOff();
  Serial.println("Prepare to move. Recording starts after countdown:");
  for (int i = 3; i > 0; --i) {
    Serial.println(i);
    delay(1000);
  }
  Serial.println("RECORDING: move continuously for 15 seconds.");
  uint32_t start = millis(), lastProgress = start;
  uint32_t count = 0, clipped = 0;
  double sum = 0, axisSum[3] = {0, 0, 0};
  float maximum = 0;
  while (millis() - start < RECORD_MS) {
    float v[3];
    if (!readGyro(v)) {
      sensorError();
      return;
    }
    // 饱和数据不能用于建立阈值。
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
    return;
  }
  float mean = sum / count;
  if (!isfinite(mean) || mean <= 0) {
    Serial.println("REJECTED: invalid mean. Send s to repeat.");
    return;
  }
  Serial.println("========== RESULT ==========");
  Serial.printf("Samples = %lu\n", (unsigned long)count);
  Serial.printf("Mean |X| = %.3f deg/s\n", axisSum[0] / count);
  Serial.printf("Mean |Y| = %.3f deg/s\n", axisSum[1] / count);
  Serial.printf("Mean |Z| = %.3f deg/s\n", axisSum[2] / count);
  Serial.printf("Peak = %.3f deg/s\n", maximum);
  Serial.printf("MEAN / NEW THRESHOLD = %.3f deg/s\n", mean);
  Serial.printf("Calculation: %.3f / %lu = %.3f\n",
                sum, (unsigned long)count, mean);
  threshold = mean;
  bool saved = storageOK &&
               memory.putFloat("mean-max-v1", threshold) == sizeof(float);
  Serial.println(saved ? "SAVED: retained after power OFF."
                       : "NOT SAVED: active until power OFF only.");
  Serial.printf("For a fixed constant: const float THRESHOLD = %.3ff;\n",
                threshold);
  Serial.println("Below/equal: GREEN sequential breathing (3 s). Above: RED synchronous breathing (1 s).");
  Serial.println("Send s to replace the threshold with a NEW 15-second recording.");
  lastRead = millis();
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; ++i) {
    pinMode(RED[i], OUTPUT);
    pinMode(GREEN[i], OUTPUT);
  }
  lightsOff();
  delay(1200);
  Serial.println("RunSense: threshold capture + sequential GREEN / synchronous RED breathing");
  if (!Wire.begin(8, 9, 100000)) { sensorError(); return; }
  Wire.setTimeOut(30);
  if (!initSensor() || !calibrateBias()) { sensorError(); return; }
  storageOK = memory.begin("runsense", false);
  if (storageOK) threshold = memory.getFloat("mean-max-v1", 0);
  if (!isfinite(threshold) || threshold <= 0 || threshold > 1020) threshold = 0;
  ready = true;
  Serial.printf("READY. Current threshold = %.3f deg/s\n", threshold);
  Serial.println("Send s to start a 15-second recording after a 3-second countdown.");
  if (threshold == 0) Serial.println("No threshold yet: all lights remain OFF.");
}

void loop() {
  if (!ready) { delay(10); return; }
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 's' || command == 'S') {
      // 清除本次命令的换行或重复字符，避免连续启动采集。
      while (Serial.available()) Serial.read();
      recordThreshold();
      // 采集期间输入的字符不启动下一次采集。
      while (Serial.available()) Serial.read();
      if (!ready) return;
    }
  }
  uint32_t now = millis();
  if (now - lastRead < 10) { delay(1); return; }
  lastRead = now;
  float v[3];
  if (!readGyro(v)) { sensorError(); return; }
  for (int i = 0; i < 3; ++i) v[i] -= bias[i];
  float current = motionValue(v);
  // 没有有效阈值时保持熄灭；阈值相等时属于绿灯状态。
  now = millis();
  if (threshold <= 0) {
    selectLightMode(LIGHTS_OFF, now);
  } else {
    selectLightMode(current > threshold ? RED_SYNC : GREEN_SEQUENCE, now);
  }
  renderLights(now);
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("NOW=%.2f | THRESHOLD=%.2f deg/s | %s\n",
                  current, threshold, lightLabel());
  }
}
