#ifndef GROUND_WHEEL_H
#define GROUND_WHEEL_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 地轮状态
typedef enum {
    GROUND_WHEEL_STATE_IDLE,
    GROUND_WHEEL_STATE_INITIALIZING,
    GROUND_WHEEL_STATE_RUNNING,
    GROUND_WHEEL_STATE_ERROR
} Ground_Wheel_State_t;

// 函数声明
void Ground_Wheel_Init(void);
void Ground_Wheel_Update(void);
Ground_Wheel_State_t Ground_Wheel_GetState(void);

// 脉冲计数和速度获取
int32_t Ground_Wheel_GetPulseCount(void);
void Ground_Wheel_ResetPulseCount(void);
int32_t Ground_Wheel_GetDeltaPulses(void);

// 距离计算
float Ground_Wheel_GetDistanceCM(void);
float Ground_Wheel_GetDeltaDistanceCM(void);
float Ground_Wheel_CalculateDistanceFromPulses(int32_t pulses);

// 速度获取（已滤波）
float Ground_Wheel_GetSpeedCMS(void);
float Ground_Wheel_GetSpeedKMH(void);
float Ground_Wheel_GetRawSpeedCMS(void);

// 速度滤波
void Ground_Wheel_SetFilterAlpha(float alpha);
float Ground_Wheel_GetFilterAlpha(void);

// 方向检测
bool Ground_Wheel_GetDirection(void);

// 数据有效性
bool Ground_Wheel_IsValid(void);

// 中断处理函数 (内部使用)
void Ground_Wheel_GPIO_IRQHandler(void);

// 速度校准
void Ground_Wheel_StartCalibration(float known_distance_m);
void Ground_Wheel_StopCalibration(void);
float Ground_Wheel_GetCalibrationFactor(void);

#endif // GROUND_WHEEL_H
