# RunSense · 多模态跑步防护设备

双创项目（2026PY—664）硬件测试代码记录仓库。

- 主控：ESP32-S3 DevKitC-1（N16R8）
- 传感器：双 MPU6050（大腿 0x68 / 小腿 0x69）+ FSR402 足底压力
- 显示：SSD1306 OLED 128×64（0x3C）
- 反馈：红色 LED ×3（GPIO15/16/17）、绿色 LED ×3（GPIO5/6/7）

## 测试记录

| 编号 | 日期 | 测试内容 | 代码位置 | 结果 |
|---|---|---|---|---|
| 01 | 2026-10-11 | 双 MPU6050 原始 I2C 读取（无 OLED / LED） | `tests/01_mpu6050_raw_i2c/` | 通过 |
| 02 | 2026-10-18 | 双 MPU6050 + OLED + LED 首次联调 | `tests/02_mpu6050_oled_led/` | 通过 |
| 03 | 2026-10-18 | 同上（第二版快照，与 02 内容相同） | `tests/03_mpu6050_oled_led_v2/` | 通过 |
| 04 | 2026-11-20 | 完整系统：双 MPU + FSR402 + OLED + LED（时间归一化速度、速度/压力双触发） | `tests/04_full_system/` | 通过 |
| 05 | 2026-12-21 | **焊接重连版**：双 MPU6050（大腿 0x68 / 小腿 0x69）+ 六颗 LED | `tests/05_soldered_dual_mpu_led/` | 待测试 |
| 07 | 2026-12-22 | 单 MPU6050 陀螺仪测试：绿灯呼吸 / 红灯流水 | `tests/07_sphere_controller/` | 原始测试版 |
| 08 | 2026-12-22 | 单 MPU6050 15 秒学习阈值并保存到 NVS | `tests/08_RunSense_LearnThreshold/` | 原始测试版 |
| 09 | 2026-12-22 | **最终融合版**：单 MPU6050 三档 LED（低=绿灯慢呼吸 / 中=三个绿灯一起快呼吸闪烁 / 高=红灯流水）+ 阈值学习保存 | `tests/09_RunSense_ThreeZone/` | 最新 |

> 说明：02 与 03 是同一份代码的两个历史文件，保留以还原调试时间线。完整接线说明见 [docs/接线方案_焊接版.md](docs/接线方案_焊接版.md)。

## 接线速查（当前阶段）

| 模块 | 连接 |
|---|---|
| 大腿 MPU6050 | VCC→3V3，GND→GND，SDA→GPIO8，SCL→GPIO9，**AD0→GND**（0x68） |
| 小腿 MPU6050 | VCC→3V3，GND→GND，SDA→GPIO8，SCL→GPIO9，**AD0→3V3**（0x69） |
| 红灯 ×3 | GPIO15 / 16 / 17 → 220Ω → LED+，LED− → GND |
| 绿灯 ×3 | GPIO5 / 6 / 7 → 220Ω → LED+，LED− → GND |

## 烧录设置

- Board：ESP32S3 Dev Module（`esp32:esp32:esp32s3`）
- Flash Size：16MB，PSRAM：OPI PSRAM，USB CDC On Boot：Enabled
- 串口监视器：115200

## 如何新增一次测试记录

1. 在 `tests/` 下新建 `NN_YYYY-MM-DD_测试名/`，放入 `.ino`（文件夹名与 `.ino` 同名）。
2. 更新本 README 的测试记录表。
3. 提交并推送，commit 信息写清测试内容。
