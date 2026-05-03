#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 编码器状态
typedef enum {
    ENCODER_STATE_IDLE,
    ENCODER_STATE_INITIALIZING,
    ENCODER_STATE_RUNNING,
    ENCODER_STATE_ERROR
} Encoder_State_t;

// 编码器方向
typedef enum {
    ENCODER_DIR_FORWARD = 0,
    ENCODER_DIR_BACKWARD = 1
} Encoder_Direction_t;

// 函数声明
void Encoder_Init(void);
void Encoder_Update(void);
Encoder_State_t Encoder_GetState(void);

// 脉冲计数相关
int32_t Encoder_GetPulseCount(void);
void Encoder_ResetPulseCount(void);
int32_t Encoder_GetDeltaPulses(void);

// 距离计算
float Encoder_GetDistanceCM(void);
float Encoder_GetDeltaDistanceCM(void);
float Encoder_CalculateDistanceFromPulses(int32_t pulses);

// 速度计算
float Encoder_GetSpeedCMS(void);
float Encoder_GetSpeedKMH(void);

// 方向检测
Encoder_Direction_t Encoder_GetDirection(void);

// 与GPS校准相关
void Encoder_StartCalibration(void);
void Encoder_StopCalibration(void);
bool Encoder_IsCalibrating(void);
float Encoder_GetCalibrationFactor(void);
void Encoder_SetCalibrationFactor(float factor);

// 偏差校正
float Encoder_GetGPSEncoderDeviation(void);
void Encoder_UpdateGPSReference(float gps_distance_m);

// 中断处理函数 (内部使用)
void Encoder_GPIO_IRQHandler(void);

#endif // ENCODER_H
