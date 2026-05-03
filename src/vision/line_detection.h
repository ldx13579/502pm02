#ifndef LINE_DETECTION_H
#define LINE_DETECTION_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 图像参数
#define IMAGE_BUFFER_SIZE (IMAGE_WIDTH * IMAGE_HEIGHT)

// 行线检测状态
typedef enum {
    LINE_DET_STATE_IDLE,
    LINE_DET_STATE_INITIALIZING,
    LINE_DET_STATE_CAPTURING,
    LINE_DET_STATE_PROCESSING,
    LINE_DET_STATE_RUNNING,
    LINE_DET_STATE_ERROR
} Line_Detection_State_t;

// 图像处理结果
typedef struct {
    uint16_t left_edge;           // 左边缘位置
    uint16_t right_edge;          // 右边缘位置
    uint16_t center_position;     // 中心位置
    float confidence;             // 检测置信度
    bool detected;                // 是否检测到行线
    float deviation_cm;           // 偏差 (厘米)
    float angle_deg;              // 行线角度 (度)
} Line_Detection_Result_t;

// 函数声明
void Line_Detection_Init(void);
void Line_Detection_Update(void);
Line_Detection_State_t Line_Detection_GetState(void);

// 核心检测函数
bool Line_Detection_Run(uint8_t *image_buffer);
Line_Detection_Result_t* Line_Detection_GetResult(void);

// 图像处理函数
void Line_Detection_Grayscale(const uint8_t *rgb_buffer, uint8_t *gray_buffer);
void Line_Detection_Binarize(const uint8_t *gray_buffer, uint8_t *binary_buffer, uint8_t threshold);
void Line_Detection_EdgeDetection(const uint8_t *binary_buffer, uint8_t *edge_buffer);

// 行线提取函数
bool Line_Detection_FindLine(const uint8_t *edge_buffer, Line_Detection_Result_t *result);
bool Line_Detection_FindLineInROI(const uint8_t *image_buffer, uint16_t roi_y, uint16_t roi_height,
                                  Line_Detection_Result_t *result);

// 偏差计算
float Line_Detection_CalculateDeviation(uint16_t center_position, uint16_t image_center,
                                         float pixels_per_cm);
float Line_Detection_CalculateAngle(const uint8_t *image_buffer, Line_Detection_Result_t *result);

// 模拟测试函数（无硬件时使用）
void Line_Detection_GenerateTestImage(uint8_t *buffer, float deviation_cm, float angle_deg);
void Line_Detection_EnableSimulation(bool enable);
bool Line_Detection_IsSimulationEnabled(void);

// 状态获取
float Line_Detection_GetDeviation(void);
float Line_Detection_GetConfidence(void);
bool Line_Detection_IsLineDetected(void);

// 像素到实际距离的转换
void Line_Detection_SetPixelsPerCM(float ppcm);
float Line_Detection_GetPixelsPerCM(void);

// 阈值调整
void Line_Detection_SetThreshold(uint8_t threshold);
uint8_t Line_Detection_GetThreshold(void);

#endif // LINE_DETECTION_H
