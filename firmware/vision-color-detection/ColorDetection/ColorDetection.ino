#include "camera_setting.h"
#include "color_detection.hpp"
#include "iic_data_send.hpp"

static QueueHandle_t xQueueAIFrame = NULL;
static QueueHandle_t xQueueTrackData = NULL;

/*
 * 串口调试任务: 实时打印循迹偏差值和斜率
 * 波特率 115200
 */
static void task_serial_debug(void *arg)
{
    track_data_t data;
    while (true) {
        if (xQueueReceive(xQueueTrackData, &data, portMAX_DELAY)) {
            Serial.printf("dev:%d, slope:%d\r\n",
                          data.deviation, data.slope);
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    /* 创建图像传输队列 */
    xQueueAIFrame = xQueueCreate(2, sizeof(camera_fb_t *));

    /* 创建循迹数据队列 */
    xQueueTrackData = xQueueCreate(2, sizeof(track_data_t));

    /* 注册摄像头采集任务 */
    register_camera(PIXFORMAT_RGB565, FRAMESIZE_240X240, 4, xQueueAIFrame);

    /* 注册黑色胶带循迹检测任务 */
    register_color_detection(xQueueAIFrame, NULL, xQueueTrackData, NULL, true);

    /* 注册 I2C 从机, 向平衡小车 S3 输出循迹数据 */
    register_iic_data_send(xQueueTrackData, NULL);

    /* 注册串口调试任务 */
    xTaskCreatePinnedToCore(task_serial_debug, "serial_debug",
                            2 * 1024, NULL, 3, NULL, 1);
}

void loop()
{
}
