#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/* 画面宽度(像素), 与 FRAMESIZE 对应 */
#define IMAGE_WIDTH  240
#define IMAGE_HEIGHT 240

/* 黑色胶带循迹数据结构 */
typedef struct
{
    int8_t deviation;       /* 中心偏差值: -128 ~ 127, 0=居中, 负=偏左, 正=偏右 */
    int8_t slope;           /* 斜率(角度映射): -128 ~ 127, 0=垂直, 负=左倾, 正=右倾 */
} track_data_t;

void register_color_detection(const QueueHandle_t frame_i,
                              const QueueHandle_t event,
                              const QueueHandle_t result,
                              const QueueHandle_t frame_o,
                              const bool camera_fb_return);
