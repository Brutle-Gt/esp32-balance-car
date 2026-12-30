#include "iic_data_send.hpp"
#include "Wire.h"

#define I2C_SLAVE_ADDRESS 0x52

static QueueHandle_t xQueueResultI = NULL;
static QueueHandle_t xQueueResultO = NULL;

static const char *TAG = "iic_data_send";
static const int sdaPin = 47;
static const int sclPin = 48;
static const uint32_t i2cFrequency = 100000;

/* 最新的循迹数据缓存 */
static track_data_t g_track_data;
static uint8_t rec = 0x00;           /* 主机请求的寄存器地址, 默认0x00 */
static uint8_t send_data[4] = {0};   /* 发送缓冲区 */

/* I2C 主机写入回调: 记录主机要读的寄存器地址 */
static void iic_receive(int len)
{
    while (Wire.available()) {
        rec = Wire.read();
    }
}

/* I2C 主机读取回调: 返回对应寄存器的循迹数据 */
static void iic_request()
{
    switch (rec) {
    case 0x00:
        /*
         * 寄存器 0x00: 循迹数据
         * data[0] = deviation (int8_t, -128~127, 0=居中, 负=偏左, 正=偏右)
         * data[1] = slope     (int8_t, -128~127, 0=垂直, 负=左倾, 正=右倾)
         * data[2] = 预留
         * data[3] = 预留
         */
        send_data[0] = (uint8_t)g_track_data.deviation;
        send_data[1] = (uint8_t)g_track_data.slope;
        send_data[2] = 0;
        send_data[3] = 0;
        break;

    default:
        /* 未定义的寄存器返回 0 */
        send_data[0] = 0;
        send_data[1] = 0;
        send_data[2] = 0;
        send_data[3] = 0;
        break;
    }

    Wire.slaveWrite(send_data, sizeof(send_data));
}

static void task_process_handler(void *arg)
{
    /* I2C 从机初始化 */
    Wire.begin((uint8_t)I2C_SLAVE_ADDRESS, sdaPin, sclPin, i2cFrequency);
    Wire.onReceive(iic_receive);
    Wire.onRequest(iic_request);

    while (true) {
        /* 从颜色检测队列获取最新的循迹数据 */
        if (xQueueReceive(xQueueResultI, &g_track_data, portMAX_DELAY)) {
            /* 数据已更新到 g_track_data, I2C 主机读取时自动返回 */
        }
    }
}

void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o)
{
    xQueueResultI = result_i;
    xQueueResultO = result_o;

    xTaskCreatePinnedToCore(task_process_handler, TAG, 4 * 1024, NULL, 5, NULL, 1);
}
