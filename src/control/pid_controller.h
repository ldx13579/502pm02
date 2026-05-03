#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// PID输出模式
typedef enum {
    PID_OUTPUT_ANGLE,       // 输出角度修正 (度)
    PID_OUTPUT_DISTANCE,    // 输出距离修正 (厘米)
    PID_OUTPUT_PWM          // 输出PWM占空比 (0-100%)
} PID_Output_Mode_t;

// 函数声明
void PID_Init(void);
void PID_Reset(void);

// PID参数设置
void PID_SetTunings(float kp, float ki, float kd);
void PID_GetTunings(float *kp, float *ki, float *kd);

// 目标值设置
void PID_SetSetpoint(float setpoint);
float PID_GetSetpoint(void);

// 输出限制设置
void PID_SetOutputLimits(float min, float max);
void PID_SetIntegralLimits(float max);
void PID_SetDeadZone(float dead_zone);

// 核心计算函数
float PID_Compute(float input);
float PID_ComputeWithTime(float input, uint32_t delta_time_ms);

// 状态获取
float PID_GetOutput(void);
float PID_GetError(void);
float PID_GetIntegral(void);
float PID_GetDerivative(void);
bool PID_IsInDeadZone(void);

// 高级功能
void PID_SetOutputMode(PID_Output_Mode_t mode);
PID_Output_Mode_t PID_GetOutputMode(void);

// 行线纠偏专用函数
float PID_ComputeLineCorrection(float deviation_cm);
float PID_GetLastCorrection(void);

// 自动调参（简化版）
void PID_AutoTuneStart(float target_deviation);
void PID_AutoTuneStep(float input);
bool PID_AutoTuneComplete(void);
void PID_AutoTuneGetResults(float *kp, float *ki, float *kd);

#endif // PID_CONTROLLER_H
