#include "color_detection.hpp"
#include "esp_log.h"
#include "esp_camera.h"
#include "dl_image.hpp"
#include "fb_gfx.h"
#include "color_detector.hpp"
#include "who_ai_utils.hpp"

using namespace std;
using namespace dl;

static const char *TAG = "color_detection";

static QueueHandle_t xQueueFrameI = NULL;
static QueueHandle_t xQueueEvent = NULL;
static QueueHandle_t xQueueFrameO = NULL;
static QueueHandle_t xQueueResult = NULL;

static bool gReturnFB = true;

/* 循迹结果 */
static track_data_t g_track_data;

/*
 * 黑色胶带颜色阈值 (HSL色彩空间)
 * 黑色特征: 亮度(L)极低, H和S无所谓
 * {H_min, H_max, S_min, S_max, L_min, L_max}
 * 用户可根据实际胶带和环境光调整以下阈值:
 *   - 如果黑色检测不到, 增大 L_max (如 60→80)
 *   - 如果误检太多,  减小 L_max (如 60→40)
 *   - 如果胶带有反光, 降低 S_max (如 255→200)
 */
vector<color_info_t> std_color_info = {
    {{0, 180, 0, 255, 0, 60}, 128, "black"}
};

/*
 * 计算黑色胶带中心偏差值 和 斜率
 *
 * deviation: 黑线中心X - 画面中心X, 映射到 [-128, 127]
 *   负值 = 黑线偏左, 小车应左转
 *   正值 = 黑线偏右, 小车应右转
 *   0    = 黑线居中, 小车直行
 *
 * slope: 黑线在画面中的倾斜角度映射到 [-128, 127]
 *   基于连通域 box 几何关系反推线段倾斜角:
 *     假设黑线为矩形线段(宽w, 高h), 倾斜角θ
 *     轴对齐外接矩形 box: box_w = w*cosθ + h*|sinθ|, box_h = h*cosθ + w*|sinθ|
 *     已知 area = w*h, 可解出 tanθ ≈ box_w / box_h (当 w << h 时)
 *   方向: center_x vs box_cx 的偏移符号确定倾斜方向
 *   0    = 黑线垂直(正对小车)
 *   负值 = 黑线向左倾斜(\)
 *   正值 = 黑线向右倾斜(/)
 *   幅度 = 倾斜程度
 */
static void compute_track_deviation(vector<color_detect_result_t> &results)
{
    if (results.size() == 0) {
        g_track_data.deviation = 0;
        g_track_data.slope     = 0;
        return;
    }

    /* 找面积最大的黑色块 */
    int max_idx = 0;
    int max_area = 0;
    for (int i = 0; i < (int)results.size(); i++) {
        if (results[i].area > max_area) {
            max_area = results[i].area;
            max_idx = i;
        }
    }

    int center_x = results[max_idx].center[0];
    int center_y = results[max_idx].center[1];
    int mid_x = IMAGE_WIDTH / 2;                    /* 画面中心 X = 120 */

    /* 1. 中心偏差值: 映射到 [-128, 127] */
    int raw_dev = center_x - mid_x;                 /* 原始偏差: -120 ~ +120 */
    int8_t deviation = (int8_t)(raw_dev * 127 / mid_x);
    if (deviation < -128) deviation = -128;
    if (deviation >  127) deviation =  127;

    /* 2. 斜率计算 — 基于 box 几何反推
     *
     * box[0]=左上X, box[1]=左上Y, box[2]=右下X, box[3]=右下Y
     *
     * 模型: 黑线近似为矩形线段, 宽w, 高h, 倾斜角θ
     * 轴对齐外接矩形: box_w = w*cosθ + h*|sinθ|, box_h = h*cosθ + w*|sinθ|
     * 面积: area = w * h
     *
     * 当 w << h 时 (黑线细长):
     *   box_w ≈ h*|sinθ| + w (w 贡献很小)
     *   box_h ≈ h*cosθ + w*|sinθ|
     *   tanθ ≈ (box_w - w) / (box_h - w)
     *
     * 近似: 用 area / box_h 估算线宽 w_est,
     *       则水平偏移 ≈ box_w - w_est (去掉线宽后就是倾斜带来的)
     *       垂直跨度 ≈ box_h - w_est
     *       tanθ ≈ (box_w - w_est) / (box_h - w_est)
     */
    int box_w = results[max_idx].box[2] - results[max_idx].box[0];
    int box_h = results[max_idx].box[3] - results[max_idx].box[1];

    int8_t slope = 0;
    if (box_h > 0 && max_area > 0) {
        /* 估算线宽: area / box_h (近似, 垂直时最准) */
        int w_est = max_area / box_h;
        if (w_est < 2) w_est = 2;    /* 最小线宽保护 */
        if (w_est > box_w) w_est = box_w;

        /* 去掉线宽后的有效跨度 */
        int eff_w = box_w - w_est;
        int eff_h = box_h - w_est;
        if (eff_w < 0) eff_w = 0;
        if (eff_h < 1) eff_h = 1;

        /*
         * 倾斜角: tanθ = eff_w / eff_h
         * 映射到 [-127, 127]:
         *   θ=0°  → 0
         *   θ=45° → tan=1.0 → 127
         *   θ>45° → 钳位到 127
         */
        float tan_theta = (float)eff_w / (float)eff_h;
        int slope_mag = (int)(tan_theta * 127.0f);
        if (slope_mag > 127) slope_mag = 127;

        /*
         * 方向判断:
         *   利用质心(center_x) 与 box几何中心(box_cx) 的偏移判断方向
         *   黑线右倾(/): 线段从左下到右上, 质心X偏右 → center_x > box_cx → 正
         *   黑线左倾(\): 线段从左上到右下, 质心X偏左 → center_x < box_cx → 负
         */
        int box_cx = (results[max_idx].box[0] + results[max_idx].box[2]) / 2;
        int dir = center_x - box_cx;

        if (dir > 0) {
            slope = (int8_t)slope_mag;       /* 右倾(/) */
        } else if (dir < 0) {
            slope = (int8_t)(-slope_mag);    /* 左倾(\) */
        } else {
            slope = 0;                       /* 垂直 */
        }
    }

    g_track_data.deviation = deviation;
    g_track_data.slope     = slope;

    /* 调试输出, 正式使用可注释掉 */
    ESP_LOGI(TAG, "Black track: cx=%d cy=%d dev=%d slope=%d box=(%d,%d,%d,%d) area=%d",
             center_x, center_y, deviation, slope,
             results[max_idx].box[0], results[max_idx].box[1],
             results[max_idx].box[2], results[max_idx].box[3],
             max_area);
}

static void task_process_handler(void *arg)
{
    camera_fb_t *frame = NULL;
    ColorDetector detector;

    /* 注册黑色颜色信息 */
    for (int i = 0; i < (int)std_color_info.size(); ++i) {
        detector.register_color(std_color_info[i].color_thresh,
                                std_color_info[i].area_thresh,
                                std_color_info[i].name);
    }

    while (true) {
        if (xQueueReceive(xQueueFrameI, &frame, portMAX_DELAY)) {
            std::vector<std::vector<color_detect_result_t>> &results =
                detector.detect((uint16_t *)frame->buf,
                                {(int)frame->height, (int)frame->width, 3});

            /* 处理黑色检测结果 (results[0]) */
            if (results.size() > 0) {
                compute_track_deviation(results[0]);
            } else {
                g_track_data.deviation = 0;
                g_track_data.slope     = 0;
            }
        }

        /* 帧缓冲区处理 */
        if (xQueueFrameO) {
            xQueueSend(xQueueFrameO, &frame, portMAX_DELAY);
        } else if (gReturnFB) {
            esp_camera_fb_return(frame);
        } else {
            free(frame);
        }

        /* 发送循迹偏差到 I2C 队列 */
        if (xQueueResult) {
            xQueueSend(xQueueResult, &g_track_data, portMAX_DELAY);
        }
    }
}

static void task_event_handler(void *arg)
{
    while (true) {
    }
}

void register_color_detection(const QueueHandle_t frame_i,
                              const QueueHandle_t event,
                              const QueueHandle_t result,
                              const QueueHandle_t frame_o,
                              const bool camera_fb_return)
{
    xQueueFrameI = frame_i;
    xQueueFrameO = frame_o;
    xQueueEvent  = event;
    xQueueResult = result;
    gReturnFB    = camera_fb_return;

    xTaskCreatePinnedToCore(task_process_handler, TAG, 4 * 1024, NULL, 5, NULL, 1);
    // xTaskCreatePinnedToCore(task_event_handler, TAG, 4 * 1024, NULL, 5, NULL, 0);
}
