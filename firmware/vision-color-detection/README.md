# 视觉模块固件 · ColorDetection（ESP32-S3-EYE）

**用途**：ESP32-S3-EYE 识别地面黑色线条，通过 I2C 从机向主控发送偏差 `dev` 和倾斜量 `slope`。  
**正式版本**：`ColorDetection/ColorDetection.ino`；用于最终循迹版。

> **来源说明**：本目录基于课程提供的 ESP32-S3-EYE 视觉模块示例修改（例如串口调试/斜率等），原作者享有基础代码版权；本项目仅作学习与复现用途包含。详见仓库根目录 [NOTICE.md](../../NOTICE.md)。如果课程不允许再分发，请删除本目录并从课程资料获取原版。

## 1. 硬件与接口

- 视觉模块：ESP32-S3-EYE，摄像头 240×240；
- 模块自身 I2C 从机：引脚 SDA=GPIO47、SCL=GPIO48，速率 100kHz，从机地址 **0x52**；
- 与主控连接：4P 线（5V、GND、SDA、SCL）；主控侧 SDA=GPIO1、SCL=GPIO2（Wire1）；
- **不要同时插视觉模块的 Type-C 和 4P 5V**；
- 烧录时用 Arduino IDE 打开 `ColorDetection/ColorDetection.ino`，板型/PSRAM/摄像头配置按课程环境设置。

## 2. 数据格式（以代码为准）

主控读取寄存器 `0x00`，返回 4 字节：

| 字节 | 含义 |
|---|---|
| `data[0]` | `deviation`（int8，画面中心偏差；>0 表示黑线在画面左侧） |
| `data[1]` | `slope`（int8，黑线倾斜量） |
| `data[2]`、`data[3]` | 预留 0 |

> 子目录 `ColorDetection/README.md` 是课程提供的早期接口说明，里面把 `data[1]` 写为“检测状态（0/1）”。**实际代码发送的是 `slope`**，主控也按 slope 使用；以 `iic_data_send.cpp` 和本项目代码为准。

丢线时视觉返回 `dev=0, slope=0`；主控侧通过“此前大偏差 → 突然全 0”的启发式判断做 350ms 保持（见 [technical-notes.md](../../docs/technical-notes.md)）。

## 3. 目录文件

- `ColorDetection.ino`：初始化摄像头、颜色检测任务与 I2C 从机任务；
- `color_detection.cpp/.hpp`：颜色/黑色线条检测，计算偏差和斜率；
- `iic_data_send.cpp/.hpp`：I2C 从机与数据打包；
- `camera_setting.c/.h`、`who_ai_utils.cpp/.hpp`：摄像头与视觉基础配置；
- `README.md`：课程提供的接口说明（保留原文）。

串口调试版（通过 USB 串口打印 `dev/slope`、关闭 I2C 从机的版本）不包含在本精简仓库中；正式循迹请使用本目录的 `ColorDetection`。

## 4. 与主控的配套

- 循迹主控：`../line-follow-26/balance-ok-line-follow-adaptive-speed26/`；
- 上电后主控扫描 0x52，串口打印 `Camera module (0x52) found.`；正常运行时 `cam=1`；
- 主控侧每 50ms 读取一次；丢线保持 350ms；相机 I2C 连续失败 20 次时速度目标清零并继续平衡。

## 5. 相关工作

- [最终循迹主控 README](../line-follow-26/balance-ok-line-follow-adaptive-speed26/README.md)
- [硬件接线](../../hardware/README.md)
- [技术说明](../../docs/technical-notes.md)
