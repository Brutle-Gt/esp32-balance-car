#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "color_detection.hpp"

/*
 * I2C 从机, 向上位机输出黑色胶带循迹偏差值
 * 数据格式见 README.md
 */
void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o);
