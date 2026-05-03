#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 传感器状态
typedef enum {
    IR_SENSOR_IDLE,           // 空闲
    IR_SENSOR_WAITING,        // 等待种子
    IR_SENSOR_DETECTED,       // 检测到种子
    IR_SENSOR_MISSED          // 未检测到种子（漏播）
} IR_SensorState_t;

// 传感器位置
typedef enum {
    IR_SENSOR_LEFT = 0,
    IR_SENSOR_RIGHT = 1
} IR_SensorPosition_t;

// 传感器数据结构
typedef struct {
    uint8_t pin;
    IR_SensorState_t state;
    bool last_value;
    uint32_t detection_time;
    uint32_t detection_count;
    uint32_t miss_count;
} IR_Sensor_t;

// 全局传感器实例
extern IR_Sensor_t ir_sensor_left;
extern IR_Sensor_t ir_sensor_right;

// 函数声明
void IR_Init(void);
void IR_Update(void);
bool IR_DetectSeed(IR_SensorPosition_t sensor);
bool IR_CheckBothSensors(void);
void IR_ResetDetection(void);

// 检测超时相关
void IR_StartDetectionTimer(uint32_t timeout_ms);
bool IR_IsDetectionTimeout(void);

// 状态获取
IR_SensorState_t IR_GetState(IR_SensorPosition_t sensor);
uint32_t IR_GetDetectionCount(IR_SensorPosition_t sensor);
uint32_t IR_GetMissCount(IR_SensorPosition_t sensor);

// 回调函数类型
typedef void (*IR_DetectionCallback)(IR_SensorPosition_t sensor, bool detected);
void IR_SetDetectionCallback(IR_DetectionCallback callback);

#endif // INFRARED_H
