#include "line_detection.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "ov7670.h"

// 静态变量
static Line_Detection_State_t detection_state = LINE_DET_STATE_IDLE;
static Line_Detection_Result_t detection_result;
static uint8_t binary_threshold = IMAGE_BINARY_THRESHOLD;
static float pixels_per_cm = 10.0f;  // 假设10像素/厘米
static bool simulation_enabled = false;
static float simulated_deviation = 0.0f;
static float simulated_angle = 0.0f;

// 图像缓冲区（简化版）
static uint8_t gray_buffer[IMAGE_BUFFER_SIZE];
static uint8_t binary_buffer[IMAGE_BUFFER_SIZE];
static uint8_t edge_buffer[IMAGE_BUFFER_SIZE];

// 列投影缓冲区
static int32_t column_projection[IMAGE_WIDTH];

void Line_Detection_Init(void) {
    detection_state = LINE_DET_STATE_INITIALIZING;
    
    // 清零检测结果
    memset(&detection_result, 0, sizeof(Line_Detection_Result_t));
    detection_result.center_position = IMAGE_WIDTH / 2;
    detection_result.confidence = 0.0f;
    detection_result.detected = false;
    detection_result.deviation_cm = 0.0f;
    detection_result.angle_deg = 0.0f;
    
    // 清零缓冲区
    memset(gray_buffer, 0, sizeof(gray_buffer));
    memset(binary_buffer, 0, sizeof(binary_buffer));
    memset(edge_buffer, 0, sizeof(edge_buffer));
    memset(column_projection, 0, sizeof(column_projection));
    
    // 初始化模拟参数
    simulation_enabled = true;  // 默认启用模拟
    simulated_deviation = 0.0f;
    simulated_angle = 0.0f;
    
    // 设置默认参数
    binary_threshold = IMAGE_BINARY_THRESHOLD;
    pixels_per_cm = 10.0f;
    
    // 初始化OV7670摄像头
    OV7670_Init();
    
    detection_state = LINE_DET_STATE_RUNNING;
    
    printf("[LINE_DETECTION] Line detection initialized\n");
    printf("[LINE_DETECTION] Image size: %dx%d\n", IMAGE_WIDTH, IMAGE_HEIGHT);
    printf("[LINE_DETECTION] ROI: y=%d, height=%d\n", IMAGE_ROI_Y_START, IMAGE_ROI_Y_HEIGHT);
    if (simulation_enabled) {
        printf("[LINE_DETECTION] Mode: Simulation\n");
    } else {
        printf("[LINE_DETECTION] Mode: Hardware (OV7670)\n");
    }
}

void Line_Detection_Update(void) {
    if (detection_state != LINE_DET_STATE_RUNNING) {
        return;
    }
    
    detection_state = LINE_DET_STATE_CAPTURING;
    
    if (simulation_enabled) {
        // 模拟模式：生成模拟的检测结果
        detection_result.center_position = (uint16_t)(IMAGE_WIDTH / 2 + simulated_deviation * pixels_per_cm);
        detection_result.detected = true;
        detection_result.confidence = 0.95f;
        detection_result.deviation_cm = simulated_deviation;
        detection_result.angle_deg = simulated_angle;
        detection_result.left_edge = detection_result.center_position - 5;
        detection_result.right_edge = detection_result.center_position + 5;
    } else {
        // 实际模式：使用OV7670采集图像并进行行线检测
        
        // ========== 视觉导航更新流程 ==========
        // 1. 调用 OV7670_CaptureGrayscale 采集灰度图像
        detection_state = LINE_DET_STATE_CAPTURING;
        
        bool capture_success = OV7670_CaptureGrayscale(gray_buffer, sizeof(gray_buffer));
        
        if (capture_success) {
            detection_state = LINE_DET_STATE_PROCESSING;
            
            // 2. 二值化处理
            Line_Detection_Binarize(gray_buffer, binary_buffer, binary_threshold);
            
            // 3. 边缘检测
            Line_Detection_EdgeDetection(binary_buffer, edge_buffer);
            
            // 4. 行线检测
            bool line_found = Line_Detection_FindLine(edge_buffer, &detection_result);
            
            if (line_found) {
                // 检测到行线
                detection_result.detected = true;
                
                // 计算偏差
                detection_result.deviation_cm = Line_Detection_CalculateDeviation(
                    detection_result.center_position, IMAGE_WIDTH / 2, pixels_per_cm
                );
            } else {
                // 未检测到行线
                detection_result.detected = false;
                detection_result.confidence = 0.0f;
                detection_result.deviation_cm = 0.0f;
            }
        } else {
            // 图像采集失败
            printf("[LINE_DETECTION] Warning: OV7670 capture failed: %s\n", OV7670_GetError());
            detection_result.detected = false;
            detection_result.confidence = 0.0f;
            detection_result.deviation_cm = 0.0f;
        }
        // ========== 视觉导航更新流程结束 ==========
    }
    
    // 更新全局检测结果
    line_detection_result.deviation_cm = detection_result.deviation_cm;
    line_detection_result.confidence = detection_result.confidence;
    line_detection_result.detected = detection_result.detected;
    line_detection_result.line_position = detection_result.center_position;
    line_detection_result.angle = detection_result.angle_deg;
    
    detection_state = LINE_DET_STATE_RUNNING;
}

Line_Detection_State_t Line_Detection_GetState(void) {
    return detection_state;
}

// 核心检测函数
bool Line_Detection_Run(uint8_t *image_buffer) {
    if (image_buffer == NULL) {
        return false;
    }
    
    detection_state = LINE_DET_STATE_PROCESSING;
    
    // 1. 灰度化
    Line_Detection_Grayscale(image_buffer, gray_buffer);
    
    // 2. 二值化
    Line_Detection_Binarize(gray_buffer, binary_buffer, binary_threshold);
    
    // 3. 边缘检测
    Line_Detection_EdgeDetection(binary_buffer, edge_buffer);
    
    // 4. 行线提取
    bool success = Line_Detection_FindLine(edge_buffer, &detection_result);
    
    detection_state = LINE_DET_STATE_RUNNING;
    
    return success;
}

Line_Detection_Result_t* Line_Detection_GetResult(void) {
    return &detection_result;
}

// 图像处理函数
void Line_Detection_Grayscale(const uint8_t *rgb_buffer, uint8_t *gray_buffer) {
    // 标准灰度转换: Gray = 0.299*R + 0.587*G + 0.114*B
    // 假设RGB565格式或RGB888格式
    // 这里简化处理：假设输入已经是灰度或RGB888
    
    for (uint32_t i = 0; i < IMAGE_BUFFER_SIZE; i++) {
        // 简化版：直接使用输入值（假设已灰度化）
        gray_buffer[i] = rgb_buffer[i];
    }
}

void Line_Detection_Binarize(const uint8_t *gray_buffer, uint8_t *binary_buffer, uint8_t threshold) {
    for (uint32_t i = 0; i < IMAGE_BUFFER_SIZE; i++) {
        if (gray_buffer[i] > threshold) {
            binary_buffer[i] = 255;  // 白色
        } else {
            binary_buffer[i] = 0;    // 黑色
        }
    }
}

void Line_Detection_EdgeDetection(const uint8_t *binary_buffer, uint8_t *edge_buffer) {
    // 简单的垂直边缘检测（Sobel或简单差分）
    memset(edge_buffer, 0, IMAGE_BUFFER_SIZE);
    
    // 垂直边缘检测（检测行线的左右边缘）
    for (uint16_t y = 1; y < IMAGE_HEIGHT - 1; y++) {
        for (uint16_t x = 1; x < IMAGE_WIDTH - 1; x++) {
            uint32_t idx = y * IMAGE_WIDTH + x;
            
            // 简单差分检测垂直边缘
            int16_t left = binary_buffer[idx - 1];
            int16_t right = binary_buffer[idx + 1];
            int16_t diff = right - left;
            
            if (abs(diff) > 50) {  // 阈值
                edge_buffer[idx] = 255;
            } else {
                edge_buffer[idx] = 0;
            }
        }
    }
}

// 行线提取函数
bool Line_Detection_FindLine(const uint8_t *edge_buffer, Line_Detection_Result_t *result) {
    if (result == NULL) {
        return false;
    }
    
    // 清零列投影
    memset(column_projection, 0, sizeof(column_projection));
    
    // 计算列投影（在感兴趣区域内）
    uint16_t roi_y_start = IMAGE_ROI_Y_START;
    uint16_t roi_y_end = roi_y_start + IMAGE_ROI_Y_HEIGHT;
    
    if (roi_y_end > IMAGE_HEIGHT) {
        roi_y_end = IMAGE_HEIGHT;
    }
    
    for (uint16_t y = roi_y_start; y < roi_y_end; y++) {
        for (uint16_t x = 0; x < IMAGE_WIDTH; x++) {
            uint32_t idx = y * IMAGE_WIDTH + x;
            if (edge_buffer[idx] > 128) {
                column_projection[x]++;
            }
        }
    }
    
    // 寻找峰值（行线位置）
    int32_t max_count = 0;
    uint16_t peak_x = IMAGE_WIDTH / 2;
    
    // 寻找左边缘峰值
    for (uint16_t x = 10; x < IMAGE_WIDTH / 2; x++) {
        if (column_projection[x] > max_count) {
            max_count = column_projection[x];
            peak_x = x;
        }
    }
    result->left_edge = peak_x;
    
    // 寻找右边缘峰值
    max_count = 0;
    peak_x = IMAGE_WIDTH / 2;
    for (uint16_t x = IMAGE_WIDTH / 2; x < IMAGE_WIDTH - 10; x++) {
        if (column_projection[x] > max_count) {
            max_count = column_projection[x];
            peak_x = x;
        }
    }
    result->right_edge = peak_x;
    
    // 计算中心位置
    if (result->left_edge > 0 && result->right_edge > result->left_edge) {
        result->center_position = (result->left_edge + result->right_edge) / 2;
        result->detected = true;
    } else {
        result->center_position = IMAGE_WIDTH / 2;
        result->detected = false;
    }
    
    // 计算置信度
    int32_t total_edge_pixels = 0;
    for (uint16_t x = 0; x < IMAGE_WIDTH; x++) {
        total_edge_pixels += column_projection[x];
    }
    
    if (total_edge_pixels > 100) {
        result->confidence = 0.5f + (float)total_edge_pixels / 1000.0f;
        if (result->confidence > 1.0f) result->confidence = 1.0f;
    } else {
        result->confidence = 0.1f;
    }
    
    // 计算偏差
    result->deviation_cm = Line_Detection_CalculateDeviation(
        result->center_position, IMAGE_WIDTH / 2, pixels_per_cm
    );
    
    return result->detected;
}

bool Line_Detection_FindLineInROI(const uint8_t *image_buffer, uint16_t roi_y, uint16_t roi_height,
                                  Line_Detection_Result_t *result) {
    // 简化版：直接使用主检测函数
    return Line_Detection_FindLine(image_buffer, result);
}

// 偏差计算
float Line_Detection_CalculateDeviation(uint16_t center_position, uint16_t image_center,
                                         float pixels_per_cm) {
    if (pixels_per_cm <= 0.01f) {
        pixels_per_cm = 1.0f;
    }
    
    int16_t pixel_deviation = (int16_t)center_position - (int16_t)image_center;
    float deviation_cm = (float)pixel_deviation / pixels_per_cm;
    
    return deviation_cm;
}

float Line_Detection_CalculateAngle(const uint8_t *image_buffer, Line_Detection_Result_t *result) {
    // 简化版角度计算
    // 在实际实现中，需要使用Hough变换或多ROI检测
    
    result->angle_deg = 0.0f;
    return 0.0f;
}

// 模拟测试函数
void Line_Detection_GenerateTestImage(uint8_t *buffer, float deviation_cm, float angle_deg) {
    if (buffer == NULL) {
        return;
    }
    
    // 生成一个简单的测试图像
    memset(buffer, 255, IMAGE_BUFFER_SIZE);  // 白色背景
    
    // 计算行线中心位置
    uint16_t center_x = (uint16_t)(IMAGE_WIDTH / 2 + deviation_cm * pixels_per_cm);
    
    // 绘制黑色行线（垂直）
    uint16_t line_width = 10;
    uint16_t start_x = center_x - line_width / 2;
    uint16_t end_x = start_x + line_width;
    
    for (uint16_t y = IMAGE_ROI_Y_START; y < IMAGE_ROI_Y_START + IMAGE_ROI_Y_HEIGHT; y++) {
        for (uint16_t x = start_x; x < end_x; x++) {
            if (x < IMAGE_WIDTH) {
                uint32_t idx = y * IMAGE_WIDTH + x;
                buffer[idx] = 0;  // 黑色行线
            }
        }
    }
    
    // 保存模拟参数
    simulated_deviation = deviation_cm;
    simulated_angle = angle_deg;
}

void Line_Detection_EnableSimulation(bool enable) {
    simulation_enabled = enable;
}

bool Line_Detection_IsSimulationEnabled(void) {
    return simulation_enabled;
}

// 状态获取
float Line_Detection_GetDeviation(void) {
    return detection_result.deviation_cm;
}

float Line_Detection_GetConfidence(void) {
    return detection_result.confidence;
}

bool Line_Detection_IsLineDetected(void) {
    return detection_result.detected;
}

// 像素到实际距离的转换
void Line_Detection_SetPixelsPerCM(float ppcm) {
    if (ppcm > 0.01f) {
        pixels_per_cm = ppcm;
    }
}

float Line_Detection_GetPixelsPerCM(void) {
    return pixels_per_cm;
}

// 阈值调整
void Line_Detection_SetThreshold(uint8_t threshold) {
    binary_threshold = threshold;
}

uint8_t Line_Detection_GetThreshold(void) {
    return binary_threshold;
}
