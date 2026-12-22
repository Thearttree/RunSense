#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ===== 已确认的接线 =====
// MPU：VCC->3V3，GND->GND，AD0->GND
// SDA->GPIO8，SCL->GPIO9
// 红灯：GPIO15、16、17
// 绿灯：GPIO5、6、7
// 每颗LED都需要串联自己的限流电阻，负极接GND。

constexpr uint8_t MPU_ADDR = 0x68;

const int RED_PINS[3]   = {15, 16, 17};
const int GREEN_PINS[3] = {5, 6, 7};

// ===== 后续主要调整这两个参数 =====
constexpr float GYRO_TRIGGER_DPS = 100.0f; // 触发阈值，度/秒
constexpr uint32_t RED_STEP_MS = 70;       // 红灯每70毫秒换一颗

constexpr uint32_t ALARM_HOLD_MS = 500;
constexpr uint32_t SAMPLE_MS = 10;
constexpr uint32_t BREATH_MS = 2600;
constexpr int GREEN_MAX = 200;

bool ready = false;
bool alarming = false;

uint32_t lastSample = 0;
uint32_t lastLog = 0;
uint32_t lastMotion = 0;
uint32_t alarmStart = 0;
uint32_t breathStart = 0;

float bias[3] = {0, 0, 0};
float gx = 0, gy = 0, gz = 0;
float peakRate = 0;

// 读取传感器寄存器
bool readRegisters(uint8_t reg, uint8_t *data, size_t count) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, count, true) != count) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }

  for (size_t i = 0; i < count; ++i) {
    data[i] = Wire.read();
  }

  return true;
}

// 写入传感器寄存器
bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int16_t signedWord(const uint8_t *data) {
  return static_cast<int16_t>(
    (uint16_t(data[0]) << 8) | data[1]
  );
}

// 读取三轴角速度，量程±250度/秒
bool readGyro(float *rates) {
  uint8_t data[6];

  if (!readRegisters(0x43, data, sizeof(data))) {
    return false;
  }

  for (int i = 0; i < 3; ++i) {
    rates[i] = signedWord(data + 2 * i) / 131.0f;
  }

  return true;
}

// 全部熄灭
void allOff() {
  for (int i = 0; i < 3; ++i) {
    digitalWrite(RED_PINS[i], LOW);
    analogWrite(GREEN_PINS[i], 0);
  }
}

// 传感器异常时关闭灯光
void stopWithError(const char *message) {
  ready = false;
  alarming = false;
  allOff();

  Serial.println(message);
  Serial.println("Lights OFF. Power off before inspecting wiring.");
}

// 初始化，兼容此前读取到的0x70身份值
bool initializeSensor() {
  uint8_t identity = 0;

  if (!readRegisters(0x75, &identity, 1)) {
    Serial.println("ERROR: No response at address 0x68.");
    return false;
  }

  Serial.printf("WHO_AM_I=0x%02X\n", identity);

  if (identity != 0x68 && identity != 0x70) {
    Serial.println("ERROR: Unsupported chip identity.");
    return false;
  }

  Serial.println(
    identity == 0x70
      ? "MPU6500-compatible identity"
      : "MPU6050 identity"
  );

  // 唤醒传感器
  if (!writeRegister(0x6B, 0x01)) {
    return false;
  }

  delay(100);

  // 陀螺仪±250度/秒，加速度计±2g，开启低通滤波
  if (!writeRegister(0x1B, 0x00) ||
      !writeRegister(0x1C, 0x00) ||
      !writeRegister(0x1A, 0x03)) {
    return false;
  }

  if (identity == 0x70 &&
      !writeRegister(0x1D, 0x03)) {
    return false;
  }

  return true;
}

// 开机静止校准，消除陀螺仪零偏
bool calibrateGyro() {
  Serial.println("CALIBRATING: keep the module still on the table.");

  constexpr int samples = 150;
  float sum[3] = {0, 0, 0};
  float squares[3] = {0, 0, 0};

  for (int n = 0; n < samples; ++n) {
    float rates[3];

    if (!readGyro(rates)) {
      return false;
    }

    for (int i = 0; i < 3; ++i) {
      sum[i] += rates[i];
      squares[i] += rates[i] * rates[i];
    }

    delay(10);
  }

  for (int i = 0; i < 3; ++i) {
    bias[i] = sum[i] / samples;

    float variance =
      squares[i] / samples - bias[i] * bias[i];

    if (variance < 0) {
      variance = 0;
    }

    if (sqrtf(variance) > 3.0f ||
        fabsf(bias[i]) > 20.0f) {
      Serial.println("ERROR: Movement during calibration or excessive bias.");
      Serial.println("Keep it still and press RESET to retry.");
      return false;
    }
  }

  Serial.printf(
    "Gyro bias: X=%.2f Y=%.2f Z=%.2f deg/s\n",
    bias[0], bias[1], bias[2]
  );

  return true;
}

// 根据当前状态控制灯光
void renderLights(uint32_t now) {
  if (!ready) {
    return;
  }

  if (alarming) {
    // 超过阈值：绿灯熄灭
    for (int i = 0; i < 3; ++i) {
      analogWrite(GREEN_PINS[i], 0);
    }

    // 红灯快速1->2->3循环，每次只有一颗亮
    int selected =
      ((now - alarmStart) / RED_STEP_MS) % 3;

    for (int i = 0; i < 3; ++i) {
      digitalWrite(
        RED_PINS[i],
        i == selected ? HIGH : LOW
      );
    }

  } else {
    // 正常状态：红灯熄灭
    for (int i = 0; i < 3; ++i) {
      digitalWrite(RED_PINS[i], LOW);
    }

    // 呼吸：慢亮1100ms，停250ms，
    // 慢暗1100ms，熄灭150ms
    uint32_t phase =
      (now - breathStart) % BREATH_MS;

    float brightness = 0;

    if (phase < 1100) {
      brightness =
        0.5f - 0.5f * cosf(PI * phase / 1100.0f);

    } else if (phase < 1350) {
      brightness = 1;

    } else if (phase < 2450) {
      brightness =
        0.5f +
        0.5f * cosf(PI * (phase - 1350) / 1100.0f);
    }

    int duty =
      static_cast<int>(GREEN_MAX * brightness + 0.5f);

    for (int i = 0; i < 3; ++i) {
      analogWrite(GREEN_PINS[i], duty);
    }
  }
}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 3; ++i) {
    pinMode(RED_PINS[i], OUTPUT);
    digitalWrite(RED_PINS[i], LOW);

    pinMode(GREEN_PINS[i], OUTPUT);
    analogWrite(GREEN_PINS[i], 0);
  }

  delay(1200);

  Serial.println();
  Serial.println("RunSense: green breathing / red chase");
  Serial.println("Keep the sensor STILL during startup.");

  if (!Wire.begin(8, 9, 100000)) {
    stopWithError("ERROR: Could not initialize I2C.");
    return;
  }

  Wire.setTimeOut(30);

  if (!initializeSensor()) {
    stopWithError("ERROR: Sensor initialization failed.");
    return;
  }

  if (!calibrateGyro()) {
    stopWithError("ERROR: Calibration failed.");
    return;
  }

  ready = true;
  breathStart = millis();

  Serial.printf(
    "READY. Trigger > %.1f deg/s on ANY axis.\n",
    GYRO_TRIGGER_DPS
  );
}

void loop() {
  uint32_t now = millis();

  if (!ready) {
    if (now - lastLog >= 2000) {
      lastLog = now;
      Serial.println(
        "NOT READY: lights off. See startup errors; RESET after correction."
      );
    }

    delay(2);
    return;
  }

  // 每10毫秒读取一次传感器
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;

    float rates[3];

    if (!readGyro(rates)) {
      stopWithError("ERROR: Sensor read failed.");
      return;
    }

    now = millis();

    gx = rates[0] - bias[0];
    gy = rates[1] - bias[1];
    gz = rates[2] - bias[2];

    // 取三个轴中最大的角速度绝对值
    peakRate = fmaxf(
      fabsf(gx),
      fmaxf(fabsf(gy), fabsf(gz))
    );

    if (peakRate > GYRO_TRIGGER_DPS) {
      lastMotion = now;

      if (!alarming) {
        alarming = true;
        alarmStart = now;
        Serial.println("ALERT: red chase");
      }

    } else if (
      alarming &&
      now - lastMotion >= ALARM_HOLD_MS
    ) {
      alarming = false;
      breathStart = now;
      Serial.println("RECOVERED: green breathing");
    }
  }

  renderLights(now);

  // 串口每250毫秒输出一次状态
  if (now - lastLog >= 250) {
    lastLog = now;

    Serial.printf(
      "GX=%.1f GY=%.1f GZ=%.1f | max=%.1f deg/s | %s\n",
      gx, gy, gz, peakRate,
      alarming ? "RED" : "GREEN"
    );
  }

  delay(1);
}