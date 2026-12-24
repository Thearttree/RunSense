#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// 两颗MPU共用：VCC->3V3，GND->GND，SDA->GPIO8，SCL->GPIO9。
// MPU1：AD0->GND（0x68）；MPU2：AD0->3V3（0x69）。
// 每颗LED：GPIO->独立220~330欧电阻->LED正极；LED负极->GND。
// COM口上传和查看串口；USB CDC On Boot=Disabled；串口115200。
const uint8_t ADDR[2] = {0x68, 0x69};
const int RED[3] = {15, 16, 17};
const int GREEN[3] = {5, 6, 7};

constexpr float REFERENCE_DPS = 321.255f; // 之前单MPU采集的参考值
constexpr uint32_t SAMPLE_MS = 10;
constexpr uint32_t RECORD_MS = 15000;
constexpr uint32_t BREATH_MS = 1000;     // 单次呼吸：亮0.5秒、暗0.5秒
constexpr int MAX_BRIGHTNESS = 200;
enum { LIGHTS_OFF, GREEN_SEQUENCE, RED_SYNC };

Preferences memory;
bool ready = false, storageOK = false;
uint8_t mode = LIGHTS_OFF, failedAddress = 0;
float threshold = REFERENCE_DPS;
float bias[2][3] = {{0, 0, 0}, {0, 0, 0}};
float strength[2] = {0, 0};
uint32_t modeStart = 0, lastSample = 0, lastPrint = 0;

bool readBytes(uint8_t addr, uint8_t reg, uint8_t *out, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n, true) != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < n; ++i) out[i] = Wire.read();
  return true;
}

bool writeByte(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readBoth(float out[2][3]) {
  for (int m = 0; m < 2; ++m) {
    uint8_t d[6];
    if (!readBytes(ADDR[m], 0x43, d, 6)) {
      failedAddress = ADDR[m];
      return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
      int16_t raw = static_cast<int16_t>(
        (uint16_t(d[2 * axis]) << 8) | d[2 * axis + 1]);
      out[m][axis] = raw / 32.8f; // 陀螺仪量程±1000度/秒
    }
  }
  return true;
}

float motionValue(const float v[3]) {
  return fmaxf(fabsf(v[0]), fmaxf(fabsf(v[1]), fabsf(v[2])));
}

void lightsOff() {
  mode = LIGHTS_OFF;
  for (int i = 0; i < 3; ++i) {
    analogWrite(RED[i], 0);
    analogWrite(GREEN[i], 0);
  }
}

void stopWithError(const char *message) {
  ready = false;
  lightsOff();
  Serial.println(message);
  if (failedAddress) Serial.printf("Failed address: 0x%02X\n", failedAddress);
  Serial.println("Lights OFF. Power OFF before checking wiring; then RESET.");
}

bool initBoth() {
  for (int m = 0; m < 2; ++m) {
    failedAddress = ADDR[m];
    uint8_t id = 0;
    if (!readBytes(ADDR[m], 0x75, &id, 1)) return false;
    Serial.printf("MPU%d address=0x%02X WHO_AM_I=0x%02X\n",
                  m + 1, ADDR[m], id);
    // AD0改变总线地址，不改变WHO_AM_I。
    if (id != 0x68 && id != 0x70) {
      Serial.println("Unsupported chip identity.");
      return false;
    }
    if (!writeByte(ADDR[m], 0x6B, 0x01)) return false;
    delay(100);
    if (!writeByte(ADDR[m], 0x1B, 0x10) ||
        !writeByte(ADDR[m], 0x1A, 0x03) ||
        !writeByte(ADDR[m], 0x19, 0x09)) return false;
  }
  failedAddress = 0;
  return true;
}

bool calibrateBoth() {
  Serial.println("ZERO CALIBRATION: keep BOTH modules STILL.");
  constexpr int count = 150;
  double sum[2][3] = {}, sq[2][3] = {};
  for (int n = 0; n < count; ++n) {
    float v[2][3];
    if (!readBoth(v)) return false;
    for (int m = 0; m < 2; ++m)
      for (int a = 0; a < 3; ++a) {
        sum[m][a] += v[m][a];
        sq[m][a] += double(v[m][a]) * v[m][a];
      }
    delay(10);
  }
  for (int m = 0; m < 2; ++m)
    for (int a = 0; a < 3; ++a) {
      bias[m][a] = sum[m][a] / count;
      double variance = sq[m][a] / count -
                        double(bias[m][a]) * bias[m][a];
      if (sqrt(fmax(0.0, variance)) > 3.0 || fabsf(bias[m][a]) > 20.0f) {
        failedAddress = ADDR[m];
        Serial.println("Module moved during zero calibration, or bias is excessive.");
        return false;
      }
    }
  return true;
}

bool validThreshold(float value) {
  return isfinite(value) && value > 0 && value <= 1020;
}

void loadThreshold() {
  storageOK = memory.begin("runsense", false);
  float saved = storageOK ? memory.getFloat("dual-max-v1", 0) : 0;
  if (validThreshold(saved)) {
    threshold = saved;
    Serial.println("Loaded saved DUAL-MPU threshold.");
  } else {
    saved = storageOK ? memory.getFloat("mean-max-v1", 0) : 0;
    threshold = validThreshold(saved) ? saved : REFERENCE_DPS;
    Serial.println("Using SINGLE-MPU reference; send s to learn from BOTH modules.");
  }
  if (!storageOK) Serial.println("NVS unavailable: new threshold cannot persist.");
}

void selectMode(uint8_t next, uint32_t now) {
  if (mode != next) {
    mode = next;
    modeStart = now;
  }
}

void renderLights(uint32_t now) {
  if (mode == LIGHTS_OFF) { lightsOff(); return; }
  uint32_t elapsed = now - modeStart;
  float phase = float(elapsed % BREATH_MS) / BREATH_MS;
  int duty = int(MAX_BRIGHTNESS *
                 (0.5f - 0.5f * cosf(2.0f * PI * phase)) + 0.5f);
  int selected = (elapsed / BREATH_MS) % 3;
  for (int i = 0; i < 3; ++i) {
    analogWrite(RED[i], mode == RED_SYNC ? duty : 0);
    analogWrite(GREEN[i],
      mode == GREEN_SEQUENCE && i == selected ? duty : 0);
  }
}

void recordThreshold() {
  lightsOff();
  Serial.println("Prepare to move BOTH modules. Countdown:");
  for (int n = 3; n > 0; --n) { Serial.println(n); delay(1000); }
  Serial.println("RECORDING: move for 15 seconds.");
  uint32_t start = millis(), progress = start, count = 0, clipped = 0;
  double sum = 0, sumEach[2] = {0, 0};
  float peak = 0;
  while (millis() - start < RECORD_MS) {
    float v[2][3];
    if (!readBoth(v)) {
      stopWithError("ERROR: read failed during recording.");
      return;
    }
    bool limited = false;
    float value[2];
    for (int m = 0; m < 2; ++m) {
      if (motionValue(v[m]) >= 990.0f) limited = true;
      for (int a = 0; a < 3; ++a) v[m][a] -= bias[m][a];
      value[m] = motionValue(v[m]);
      sumEach[m] += value[m];
    }
    if (limited) ++clipped;
    float combined = fmaxf(value[0], value[1]);
    sum += combined;
    peak = fmaxf(peak, combined);
    ++count;
    if (millis() - progress >= 1000) {
      progress = millis();
      Serial.printf("Recording: %lu / 15 s\n",
                    (unsigned long)((progress - start) / 1000));
    }
    delay(10);
  }
  if (clipped || count < 1000) {
    Serial.println("REJECTED: range limit or too few samples. Old threshold kept.");
    return;
  }
  float mean = sum / count;
  if (!validThreshold(mean)) {
    Serial.println("REJECTED: invalid mean. Old threshold kept.");
    return;
  }
  threshold = mean;
  bool saved = storageOK &&
               memory.putFloat("dual-max-v1", threshold) == sizeof(float);
  Serial.println("========== DUAL-MPU RESULT ==========");
  Serial.printf("Samples = %lu\n", (unsigned long)count);
  Serial.printf("MPU1 (0x68) mean = %.3f deg/s\n", sumEach[0] / count);
  Serial.printf("MPU2 (0x69) mean = %.3f deg/s\n", sumEach[1] / count);
  Serial.printf("Peak = %.3f deg/s\n", peak);
  Serial.printf("NEW THRESHOLD = %.3f deg/s\n", threshold);
  Serial.printf("Calculation: %.3f / %lu = %.3f\n",
                sum, (unsigned long)count, threshold);
  Serial.println(saved ? "SAVED: retained after power OFF."
                       : "NOT SAVED: active until power OFF only.");
  lastSample = millis();
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; ++i) {
    pinMode(RED[i], OUTPUT);
    pinMode(GREEN[i], OUTPUT);
  }
  lightsOff();
  delay(1200);
  Serial.println("\nRunSense: DUAL MPU + sequential GREEN / synchronous RED");
  if (!Wire.begin(8, 9, 100000)) {
    stopWithError("ERROR: I2C initialization failed."); return;
  }
  Wire.setTimeOut(30);
  if (!initBoth()) {
    stopWithError("ERROR: BOTH modules must be connected and supported."); return;
  }
  if (!calibrateBoth()) {
    stopWithError("ERROR: keep BOTH modules still, then press RESET."); return;
  }
  loadThreshold();
  ready = true;
  lastSample = millis();
  Serial.printf("READY. Threshold = %.3f deg/s\n", threshold);
  Serial.println("Slow/still: GREEN 1-2-3 breathing, total 3 s.");
  Serial.println("Either module above threshold: 3 RED breathing together, 1 s.");
  Serial.println("Send s to learn and save a new DUAL-MPU threshold (15 s).");
}

void loop() {
  if (!ready) { delay(2); return; }
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'S') {
      while (Serial.available()) Serial.read();
      recordThreshold();
      while (Serial.available()) Serial.read();
      if (!ready) return;
    }
  }
  uint32_t now = millis();
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    float v[2][3];
    if (!readBoth(v)) {
      stopWithError("ERROR: sensor disconnected or I2C read failed."); return;
    }
    for (int m = 0; m < 2; ++m) {
      for (int a = 0; a < 3; ++a) v[m][a] -= bias[m][a];
      strength[m] = motionValue(v[m]);
    }
    now = millis();
    bool fast = fmaxf(strength[0], strength[1]) > threshold;
    selectMode(fast ? RED_SYNC : GREEN_SEQUENCE, now);
  }
  renderLights(now);
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("MPU1=%.2f MPU2=%.2f | TH=%.3f deg/s | %s\n",
                  strength[0], strength[1], threshold,
                  mode == RED_SYNC ? "RED_SYNC" : "GREEN_SEQUENCE");
  }
  delay(1);
}
