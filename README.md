# ESP32-S3 两轮自平衡循迹小车

**ESP32-S3 两轮自平衡 · 视觉循迹 · 手机网页 WiFi 遥控**

> **EN:** A compact two-wheel self-balancing robot built with ESP32-S3, MPU6050, TB6612 and an ESP32-S3-EYE vision module. It keeps its balance, follows a black line, and includes a phone-browser WiFi remote as an extra feature. Final acceptance: two laps in 101 s with no line loss.

本仓库是项目的**精简代码版**：只保留最终固件及必要的文字说明，不包含图片、视频、图纸和早期实验版本。

## 项目背景

本项目是 **CSU 工训（工程训练）课程项目**，由几名本科生在课程中完成。

做这个项目的过程中，我们在平衡、循迹、丢线和 WiFi 遥控上踩了不少坑，也整理了一些调试方法和最终参数。把代码和文档开源出来，一方面是留个纪念，另一方面是希望以后同样在做平衡小车的学弟学妹，如果搜到了这里，能少走一点弯路。

如果你也是 CSU 的学弟学妹：欢迎参考、提 Issue，或者在这个基础上继续改进。😀

## 验收结果

| 项目 | 结果 |
|---|---|
| 验收时间 | 2026-12-29 上午 |
| 循迹验收 | **两圈 101 秒，全程未丢线** |
| 验收评分 | **15 分制，差 1 分满分** |
| 最终循迹配置 | 目标速度 26；固定赛道单圈练习约 44 秒 |
| 直立测试 | 小抖、轻推可回稳、保持小范围 |
| 视觉循迹 | 240×240 图像；dev/slope 经 I2C 0x52 发给主控；自适应滤波 + 丢线保持 |
| 创新功能 | 手机网页 WiFi 遥控：无 APP、200ms 心跳、800ms 断联保护、换向软启动 |

> 验收环境：固定好的赛道纸，纸面尽量平整；褶皱会影响轮子抓地，属于外部干扰，不能只靠改参数补偿。

## 功能特点

- **串级 PID 平衡**：200Hz 角度环 + 50Hz 速度环；MPU6050 互补滤波（α=0.98）+ 陀螺仪零偏校准 + D 项低通。
- **视觉循迹**：黑色线条颜色检测 → 中心偏差 `dev` 与倾斜量 `slope` → 转向 PD → 左右轮差速。
- **自适应视觉滤波**：直道用 α=0.40，大偏差或快速变化切 α=0.55，兼顾平顺与入弯响应。
- **丢线保持**：大偏差后突变 0/0 视为丢线，保留上一次有效转向 350ms；重新看到线立即恢复。
- **直立测试版**：`-5°` 平衡点、`angleKd=0.6`、速度环 `0.10 / 0.00006 / ±2.5°`、零速软增益、位置外环关闭。
- **WiFi 网页遥控**：ESP32-S3 自带 HTTP 页面；按住 200ms 心跳，松手即停，800ms 断联自动停车，前进/后退换向先停稳 300ms。
- **安全保护**：偏离平衡目标 >30° 停机；相机 I2C 连续失败 20 次速度目标清零；上电约 3s 后才使能。

## 系统组成

| 模块 | 型号/规格 | 作用 |
|---|---|---|
| 主控 | ESP32-S3 开发板/扩展板 | 控制、PWM、编码器解码、I2C、WiFi |
| 姿态传感器 | MPU6050 | 三轴加速度 + 陀螺仪；角度/角速度反馈 |
| 电机驱动 | TB6612FNG | 双路 H 桥；8 位 PWM，20kHz |
| 电机 | 2× 带正交编码器的直流减速电机 | 左右轮驱动与速度反馈 |
| 车轮 | 2× 外径 64mm、宽 26mm | 行走、转向、平衡 |
| 视觉 | ESP32-S3-EYE | 240×240 循迹；I2C 从机 0x52 |
| 电源 | 电池（87×61×24mm） | 经 TB6612 / 稳压给主控、传感器供电 |
| 结构 | 上下结构板、电机支架、相机支架、联轴器 1/2 | 承载、固定、决定重心和相机视角 |
| 遥控端 | 手机浏览器 | 连接手机 2.4GHz 热点；无需 APP |

完整 BOM、引脚表和接线顺序见 **[hardware/README.md](hardware/README.md)**。

## 控制原理

最终循迹版采用串级 PID + 视觉 PD：

| 项目 | 值 |
|---|---|
| 目标速度 | 26（左右编码器计数和 / 20ms） |
| 速度环 | `speedKp=0.1875`，`speedKi=0.0002`，限幅 ±4.0°，输出取反 |
| 角度环 | `angleKp=15`，`angleKi=0.5`，`angleKd=1.2`，`angleTarget=-4.0°` |
| 角度滤波 | 互补滤波 α=0.98；D 项 `gyroDFilt` 0.7/0.3 |
| 转向环 | `turnKp=0.13`，`turnKd=0.17`，限幅 ±80，输出 LPF 0.5/0.5 |
| 相机滤波 | α=0.40（直道）/ 0.55（大偏差或变化 >18） |
| 丢线保持 | 350ms（此前 `abs(devF)>40` 或 `abs(slopeF)>40`，随后 dev=slope=0） |
| 电机输出 | 8 位 PWM 20kHz；deadzone=10，minPWM=28，max=255；补偿 L=0.90 / R=1.00 |

> 为什么速度环输出取反？最终角度目标 = `angleTarget + speedOffset`。本车前进需要角度目标向 0° 偏；实际速度低于目标时速度误差为负，取反后 `speedOffset` 为正，车才前倾加速。详见 [docs/technical-notes.md](docs/technical-notes.md)。

## 仓库结构

```text
esp32-balance-car/
├── README.md
├── LICENSE / NOTICE.md / .gitignore
├── firmware/
│   ├── README.md
│   ├── line-follow-26/           ← 最终循迹版（验收）
│   ├── balance-only/             ← 直立测试版
│   ├── wifi-remote/              ← 手机网页 WiFi 遥控（创新点）
│   └── vision-color-detection/   ← 视觉模块固件
├── hardware/
│   └── README.md                 ← BOM、引脚、接线顺序
└── docs/
    ├── technical-notes.md        ← 设计、控制、调试过程
    ├── debugging-story.md        ← 调试心得（逐层排查）
    └── acceptance.md             ← 验收结果与测试数据
```

每个 Arduino sketch 都保持“**文件夹名 = `.ino` 文件名**”，可直接用 Arduino IDE 打开。

## 快速开始

### 1. 视觉循迹版（验收版）

1. 视觉模块（ESP32-S3-EYE）烧 `firmware/vision-color-detection/ColorDetection/ColorDetection.ino`（正式 I2C 版）；
2. 主控烧 `firmware/line-follow-26/balance-ok-line-follow-adaptive-speed26/balance-ok-line-follow-adaptive-speed26.ino`；
3. 断电接好 4P 相机线（5V、GND、SDA、SCL）和其他模块；**不要同时插视觉模块 Type-C 和 4P 5V**；
4. 串口 115200 应看到：
   ```text
   Waiting for camera (0x52) on Wire1 SDA=GPIO1 SCL=GPIO2 ...
   Camera module (0x52) found.
   Auto line-follow speed target = 26.0 (S overrides, Z stops)
   balance_ok_line_follow ready
   ```
5. 上电约 3 秒后使能；确认 `cam=1`、`tgt=26.0`；先架空/扶稳检查轮子方向，再放地面跑。

### 2. 直立测试版（不接相机）

烧 `firmware/balance-only/exam-balance-only/exam-balance-only.ino`。上电 3 秒后开始平衡；`tgt=0`；不需要视觉模块。

### 3. WiFi 遥控版（创新点）

1. 打开 `firmware/wifi-remote/balance-guide-v2-wifi-fixed/balance-guide-v2-wifi-fixed.ino`，把：
   ```cpp
   const char* WIFI_SSID = "YOUR_WIFI_SSID";
   const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
   ```
   改成你的 2.4GHz 手机热点；
2. 烧到主控（无需视觉模块）；
3. 串口 115200 看 `WiFi IP: ...`，手机连同一个热点后打开 `http://<这个IP>`；
4. 代码也启用了 mDNS，可试 `http://balancecar.local`（部分安卓浏览器/热点可能不支持，优先用 IP）。

> 说明：WiFi 版 IP 由手机热点 DHCP 分配，同热点下通常保持不变，但换手机/热点后会变。

接线和引脚详见 [hardware/README.md](hardware/README.md) 与各固件目录里的 README。

## 调试故事：为什么丢线？

这个项目最麻烦的不是写第一版代码，而是**同一个现象背后往往叠着多个原因**。以“丢线”为例：

- **先查硬件和机械**：螺丝是否松动、相机支架是否晃、轮子/联轴器是否偏摆；左右电机是否存在个体差异，转速不一样；
- **再查程序**：平衡点角度是否准确、左右轮有没有做速度补偿、速度环是否太弱、转弯调整幅度够不够；
- **最后查策略和环境**：有没有丢线保持；赛道纸是否铺平固定（同一 26 版在褶皱纸面上约 51s/圈，固定平整后约 44s/圈且基本不抖）。

问题不是一次全部暴露的，而是“查一层、改一处、再跑一轮、看一轮”，最后才形成可用的版本。完整版见 **[docs/debugging-story.md](docs/debugging-story.md)**，更详细的技术过程见 **[docs/technical-notes.md](docs/technical-notes.md)**。

## 关键取舍

| 版本 | 目标 | 结果 | 结论 |
|---|---:|---|---|
| 24 自适应版 | 24 | 试验场地连续 5～6 圈；稳但慢 | 未包含在本仓库，作为回退 |
| **26 原版** | **26** | 固定赛道 44s/圈；验收两圈 101s、无丢线 | **最终验收版** |
| 28 软速度环版 | 28 | 约 50s，前后点头 | 未采用 |
| 30 + angleKd=1.4 | 30 | 约 53s，严重点头、轮子空转 | 未采用 |

这个项目学到的最重要一点：**速度不是越高越好，稳定完赛比多抢几秒更重要**。

## 创新点：手机网页 WiFi 遥控

- 不用 APP、不用专用遥控器：ESP32-S3 直接提供 HTML/CSS/JS 页面；
- 按住按钮每 **200ms** 重发一次命令；松手、离开、失焦立即停止；
- 连续 **800ms** 收不到命令自动清零速度/转向，断联不会继续冲；
- 前进 ↔ 后退换向：先减速到 0，停稳 **300ms**，再反向；
- 目标为 0 时旁路强速度环，只保留 `angleKd=0.6` 角度环，原地基本不抖。

已知限制：连续按住前进/后退时仍略“一下一下”，当时没有继续优化；这个功能作为独立分支，不替代循迹/直立验收版。详见 [firmware/wifi-remote/balance-guide-v2-wifi-fixed/README.md](firmware/wifi-remote/balance-guide-v2-wifi-fixed/README.md)。

## 已知限制

- 26 以上速度在现有结构和控制参数下会前后点头、降低效率；28/30 实验未成功。
- 视觉帧率约 20Hz，弯道存在延迟；未使用 slope 前馈（试验过会放大摆头）。
- 丢线检测为主控侧启发式判断，没有真正的 `found` 标志位。
- WiFi 遥控连续前进/后退略有“一下一下”；WiFi 发射与电机同时工作需注意电池电压。
- 赛道纸的褶皱/翘边会显著影响抓地；测试时需铺平固定。

## 文档索引

- [硬件、引脚与接线顺序](hardware/README.md)
- [技术说明：控制、调试与实现](docs/technical-notes.md)
- [调试心得：逐层排查](docs/debugging-story.md)
- [验收结果与测试数据](docs/acceptance.md)
- 固件说明：
  - [最终循迹版](firmware/line-follow-26/balance-ok-line-follow-adaptive-speed26/README.md)
  - [直立测试版](firmware/balance-only/exam-balance-only/README.md)
  - [WiFi 遥控版](firmware/wifi-remote/balance-guide-v2-wifi-fixed/README.md)
  - [视觉模块](firmware/vision-color-detection/README.md)

## 致谢

感谢课程提供的平衡车培训资料、硬件平台、ESP32-S3 示例和 ColorDetection 视觉模块模板；感谢 ESP32 / Arduino 社区的开源库。课程资料、安装包、指导书、原始模型、图片与视频不随本仓库分发。

## License

- 本项目自己编写的代码采用 [MIT License](LICENSE)；
- 文档采用 **CC BY 4.0**，署名：本项目作者；
- 课程/第三方内容（如视觉模块基础代码、参考基线）版权归原作者，详见 [NOTICE.md](NOTICE.md)。

---

*做过的车会停在桌角，但调试时学到的方法会一直留着。*
