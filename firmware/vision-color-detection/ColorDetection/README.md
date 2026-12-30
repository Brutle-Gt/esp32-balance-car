# 黑色胶带循迹 I2C 寄存器

## 设备地址：0x52

> **本仓库使用说明（2026-12-30 补充）**
> - 实际 `iic_data_send.cpp` 发送的 4 字节为：`data[0]=deviation`、`data[1]=slope`、`data[2]=0`、`data[3]=0`；下表 `data[1]=检测状态` 是课程模板的早期约定，**以 `data[1]=slope` 为准**。
> - `color_detection.cpp` 中 `raw_dev = center_x - 120`（图像坐标系）；由于相机安装方向，主控实际看到的是“物理左侧黑线 → dev > 0”，与下方原始图像坐标示意可能相反。主控转向方向以实测和 `TURN_SIGN` 为准。

---

## 寄存器表

| 寄存器地址 | 数据格式 (unsigned char, 4字节) |
| :--------: | :------------------------------ |
|    0x00    | data[0]: 偏差值 (int8_t, -128 ~ 127)<br/>data[1]: 斜率 slope (int8_t, -128 ~ 127)<br/>data[2]: 预留 0<br/>data[3]: 预留 0 |

---

## 偏差值说明

```
       画面坐标系 (240x240)
       
   0                        240
   ┌─────────────────────────┐
   │                         │
   │   黑线偏左 → 负偏差     │  ← 画面中心 X=120
   │                         │
   │         ● 居中 → 0      │
   │                         │
   │              黑线偏右    │
   │              → 正偏差   │
   │                         │
   └─────────────────────────┘

deviation < 0  → 黑线偏左, 下位机应左转
deviation = 0  → 黑线居中, 下位机直行
deviation > 0  → 黑线偏右, 下位机应右转
```

## 下位机读取示例 (Arduino)

```cpp
#include <Wire.h>

void setup() {
    Wire.begin();        // 主机模式
    Serial.begin(115200);
}

void loop() {
    int8_t deviation;
    uint8_t found;

    Wire.requestFrom(0x52, 4);   // 从 ESP32S3-Cam 读4字节

    if (Wire.available() >= 4) {
        deviation = (int8_t)Wire.read();  // data[0]: 偏差值
        found     = Wire.read();          // data[1]: 是否检测到
        Wire.read();                      // data[2]: 预留
        Wire.read();                      // data[3]: 预留

        if (found) {
            // 有黑线, 根据 deviation 控制电机
            int steer = deviation * Kp;   // 比例控制
            // left_speed  = BASE_SPEED - steer;
            // right_speed = BASE_SPEED + steer;
        } else {
            // 黑线丢失, 停车或执行搜索策略
            // left_speed  = 0;
            // right_speed = 0;
        }
    }

    delay(20);  // 50Hz 读取频率
}
```

## 阈值调参指南

在 `color_detection.cpp` 中修改黑色阈值 `std_color_info`:

```cpp
// 格式: {{H_min, H_max, S_min, S_max, L_min, L_max}, 最小面积, "名称"}
{{0, 180, 0, 255, 0, 60}, 128, "black"}
//                   ^^
//              关键参数: L_max
//              黑色=低亮度, L_max 越小越严格
```

| 现象 | 调整方向 |
|------|----------|
| 检测不到黑色胶带 | 增大 L_max (60→80) |
| 阴影/暗区被误检 | 减小 L_max (60→40) |
| 胶带反光漏检 | 降低 S_max (255→180) |
| 噪点干扰多 | 增大最小面积 (128→256) |
