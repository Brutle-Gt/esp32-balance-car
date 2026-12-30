# 最终循迹版 · balance-ok-line-follow-adaptive-speed26

**状态**：最终验收版，冻结  
**用途**：验收循迹测试；自动目标 26  
**验收结果**：2026-12-29 两圈 **101 秒**，全程**未丢线**；固定赛道单圈练习约 **44 秒**

---

## 1. 功能

- ESP32-S3 主控 + MPU6050 + TB6612 + 编码器电机；
- ESP32-S3-EYE 视觉模块通过 I2C 从机 0x52 发送 `dev` / `slope`；
- 串级 PID 平衡（200Hz 角度环 + 50Hz 速度环）；
- 视觉转向 PD + 自适应滤波 + 主控侧丢线保持；
- 上电自动等待相机、3 秒后自动使能并循迹；
- 串口命令与周期遥测；
- 无 WiFi 遥控（WiFi 是独立分支，见 `../../wifi-remote/`）。

## 2. 实测结论

- 固定平整赛道：单圈练习约 **44 秒/圈**；验收连续两圈 **101 秒、未丢线**；
- 纸面平整、无褶皱时基本不抖；褶皱处会打滑、造成被动前后抖动，不要靠调参硬补；
- 24 版更稳但更慢；28/30 版会前后点头、轮子空转，圈速反而 50～53 秒，未采用；
- 最终验收版本的目标速度 26 是稳定性与效率的折中。

## 3. 硬件接线

主控引脚与硬件清单见 [hardware/README.md](../../../hardware/README.md)。摘要：

| 功能 | ESP32-S3 引脚 |
|---|---|
| TB6612 STBY / PWMA / AIN1 / AIN2 | GPIO4 / 5 / 6 / 7 |
| TB6612 PWMB / BIN1 / BIN2 | GPIO15 / 16 / 17 |
| 编码器 L_A / L_B / R_A / R_B | GPIO11 / 12 / 13 / 14 |
| MPU6050 I2C | SDA=GPIO8，SCL=GPIO10 |
| 视觉模块 I2C（Wire1，0x52） | SDA=GPIO1，SCL=GPIO2 |

视觉模块需先烧正式 `ColorDetection`（I2C 版）；4P 线接 5V/GND/SDA/SCL，不要同时插 Type-C 和 4P 5V。

## 4. 最终参数

| 类别 | 参数 | 值 |
|---|---|---|
| 速度 | 自动目标 | **26**（左右编码器计数和 / 20ms） |
| 速度环 | `speedKp / speedKi` | 0.1875 / 0.0002 |
| 速度环 | `SPEED_OFFSET_LIMIT` | ±4.0° |
| 速度环 | 积分分离阈值 / 积分限幅 | 160 / ±10000 |
| 角度环 | `angleKp / angleKi / angleKd` | 15 / 0.5 / 1.2 |
| 角度环 | `angleTarget` | -4.0° |
| 角度 D | `gyroDFilt` | 0.7*old + 0.3*gyroRate |
| 转向 | `turnKp / turnKd` | 0.13 / 0.17 |
| 转向 | `TURN_LIMIT` / `TURN_SIGN` | 80 / 1 |
| 相机滤波 | `CAM_DEV_ALPHA / CAM_DEV_ALPHA_FAST` | 0.40 / 0.55 |
| 相机读取 | `CAM_READ_INTERVAL_MS` | 50ms（20Hz） |
| 丢线保持 | `LOST_HOLD_MS` | 350ms |
| 电机补偿 | `motorCompL / motorCompR` | 0.90 / 1.00 |
| 电机映射 | deadzone / minPWM / max | 10 / 28 / 255（8位 LEDC，20kHz） |
| 安全 | 偏离平衡目标 | >30° 停机 |

> 最终版**没有**直道/弯道速度调度，也没有斜率前馈；这些在 28/30 实验版本里验证过效果不稳定，已撤回。

## 5. 控制逻辑摘要

- **角度环**：互补滤波 α=0.98；上电静止校准陀螺仪零偏；D 项经 `gyroDFilt`。
- **速度环**：`diff = (dL+dR) - target`；输出取反后作为角度目标偏移（`angleTarget + speedOffset`），限幅 ±4°。
- **视觉**：dev/slope 每 50ms 读取；α 在直道 0.40、大偏差/快速变化 0.55；转向 PD 输出限幅 ±80，再经 0.5/0.5 低通。
- **丢线**：此前 `abs(devF)>40` 或 `abs(slopeF)>40`，随后 dev=slope=0 → 保持上次有效转向 350ms；相机 I2C 连续失败 20 次 → 速度目标 0，继续平衡。
- **安全**：偏离平衡目标 >30° 停机并清积分；相机未找到时禁止自动循迹。

## 6. 烧录与启动

1. 视觉模块烧正式 `ColorDetection`；主控烧本 `.ino`；
2. 串口 115200，应出现：
   ```text
   Waiting for camera (0x52) on Wire1 SDA=GPIO1 SCL=GPIO2 ...
   Camera module (0x52) found.
   Auto line-follow speed target = 26.0 (S overrides, Z stops)
   balance_ok_line_follow ready
   ```
3. 约 3 秒后使能；确认 `cam=1`、`tgt=26.0`；扶稳/架空检查轮子方向，再放地面测试；
4. 若 `cam=0`，先检查视觉模块 4P、5V、固件和 I2C 接线。

## 7. 串口命令（115200，换行结尾）

| 命令 | 作用 |
|---|---|
| `S 26` | 手动设置速度目标（自动模式下一般不用） |
| `Z` | 速度目标清零，停止循迹，继续平衡 |
| `K 0.13 0.17` | 修改转向 Kp/Kd |
| `C 0.90 1.00` | 修改左右电机补偿 |
| `V 1` / `V -1` | 修改转向方向 |
| `R` | 打印当前状态 |

## 8. 相关最终固件

- 直立最终版：`../../balance-only/exam-balance-only/`
- WiFi 遥控：`../../wifi-remote/balance-guide-v2-wifi-fixed/`
- 实验版本（24/28/30）不包含在本精简仓库中，相关取舍见技术说明。

调试过程与参数取舍见 [docs/technical-notes.md](../../../docs/technical-notes.md)。
