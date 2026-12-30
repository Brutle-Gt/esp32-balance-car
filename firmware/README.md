# Firmware

本目录只保留最终固件。

| 目录 | 用途 | 状态 |
|---|---|---|
| [`line-follow-26/`](line-follow-26/balance-ok-line-follow-adaptive-speed26/README.md) | 最终循迹版（主控） | **验收使用**；两圈 101s、全程未丢线 |
| [`balance-only/`](balance-only/exam-balance-only/README.md) | 直立测试版（主控） | **验收使用**；不接相机、不自动前进 |
| [`wifi-remote/`](wifi-remote/balance-guide-v2-wifi-fixed/README.md) | 手机网页 WiFi 遥控 | 创新点/备用演示，不用于验收 |
| [`vision-color-detection/`](vision-color-detection/README.md) | 视觉模块固件（ESP32-S3-EYE） | 循迹必需；正式 I2C 版 |

## 烧录顺序（循迹版）

1. 视觉模块：烧 `vision-color-detection/ColorDetection/ColorDetection.ino`（正式 I2C 版）；
2. 主控：烧 `line-follow-26/balance-ok-line-follow-adaptive-speed26/balance-ok-line-follow-adaptive-speed26.ino`；
3. 按 [hardware/README.md](../hardware/README.md) 接线，串口 115200 检查 `Camera module (0x52) found.`、`tgt=26.0`、`cam=1`。

> 不要把循迹版和直立版混烧；WiFi 版需要先在源码里填入自己的热点信息。
