# 002｜单MPU呼吸灯测试

- 归档日期：2026-12-22（UTC）。
- 来源：上一轮交付的完整 `RunSense_BreathingFeedback.ino`，本次按用户要求归档，保留源码原样。
- [完整Arduino草图](RunSense_BreathingFeedback/RunSense_BreathingFeedback.ino)。
- 验证状态：已通过ESP32-S3编译（程序344144字节，静态RAM23868字节）；尚未验证本版实际灯光与断电恢复。
- 本版只有低、高两档，中间档未设置；整合版本将单独编号003。

## 单颗传感器与六灯接线

| 元件 | ESP32-S3 |
|---|---|
| MPU VCC | 3V3 |
| MPU GND、AD0 | GND，地址0x68 |
| MPU SDA / SCL | GPIO8 / GPIO9 |
| 红1 / 红2 / 红3 | GPIO15 / GPIO16 / GPIO17 |
| 绿1 / 绿2 / 绿3 | GPIO5 / GPIO6 / GPIO7 |

每颗LED使用独立串联限流电阻（220–330Ω），LED负极接GND。支持此前已读到的身份值0x70及0x68；身份值与总线地址不是同一概念。第二颗MPU、OLED、FSR本版不读取。

## 效果

- 不超过阈值：绿1、绿2、绿3依次各呼吸1秒，整轮3秒；每颗前0.5秒渐亮，后0.5秒渐暗，红灯灭。
- 超过阈值：三红灯同步呼吸，每轮1秒，绿灯灭。
- 开机校准、采集、无有效阈值或传感器错误时灯灭。
- 状态切换会从新呼吸周期起点开始，阈值附近频繁切换可能打断呼吸。

## 阈值与使用

1. Arduino IDE打开同名目录内的ino。开发板ESP32S3 Dev Module，COM口连接，USB CDC On Boot=Disabled，串口115200；Flash Size=16MB，N16R8可选OPI PSRAM。
2. 保留原分区设置，Erase All Flash Before Sketch Upload=Disabled，以保留NVS阈值。
3. 上电前约3秒静置，等待READY。优先读取命名空间runsense、键mean-max-v1中的阈值；用户此前截图平均阈值约321.255°/秒，但本程序未写死该值。
4. 发送s并回车，倒数3秒后连续运动15秒，重新计算并保存阈值。显示SAVED表示报告写入成功，仍需实际断电验证。
5. 阈值指标是每个样本max(|GX|,|GY|,|GZ|)的平均，单位°/秒，不是直线速度或已验证的跑姿评价分界。

## 编译环境

- 本机Arduino ESP32平台3.3.10-cn；Wire、Preferences为平台自带库。
- 编译目标：esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,CDCOnBoot=default,EraseFlash=none。
- 编译只验证源码与链接，不代表传感器接线和真实灯光已验证。
