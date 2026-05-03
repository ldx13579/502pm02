#ifndef STEERING_ACTUATOR_H
#define STEERING_ACTUATOR_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 转向方向
typedef enum {
    STEERING_LEFT = -1,
    STEERING_CENTER = 0,
    STEERING_RIGHT = 1
} Steering_Direction_t;

// 转向模式
typedef enum {
    STEERING_MODE_MANUAL,
    STEERING_MODE_AUTO,
    STEERING_MODE_VISION,
    STEERING_MODE_GPS
} Steering_Mode_t;

// 函数声明
void Steering_Init(void);
void Steering_Update(void);

// 使能/禁用
void Steering_Enable(void);
void Steering_Disable(void);
bool Steering_IsEnabled(void);

// 角度控制
void Steering_SetTargetAngle(float angle_deg);
float Steering_GetTargetAngle(void);
float Steering_GetCurrentAngle(void);
void Steering_Center(void);

// 直接控制
void Steering_SetDirection(Steering_Direction_t direction, float angle_deg);
void Steering_SetRawPWM(uint32_t pulse_us);

// 寄存器接口 (模拟硬件寄存器)
float Steering_ReadRegister(uint8_t reg_address);
void Steering_WriteRegister(uint8_t reg_address, float value);
void Steering_WriteRegisterU8(uint8_t reg_address, uint8_t value);

// 状态获取
Steering_State_t Steering_GetState(void);
bool Steering_IsAtTarget(void);
bool Steering_IsMoving(void);
uint8_t Steering_GetStatusFlags(void);

// 校准
void Steering_Calibrate(void);
void Steering_SetLimits(float max_left_deg, float max_right_deg);
void Steering_SetCenterPulse(uint32_t pulse_us);
void Steering_SetMaxLeftPulse(uint32_t pulse_us);
void Steering_SetMaxRightPulse(uint32_t pulse_us);

// 平滑控制
void Steering_SetSmoothing(float smoothing);
float Steering_GetSmoothing(void);

// 模式控制
void Steering_SetMode(Steering_Mode_t mode);
Steering_Mode_t Steering_GetMode(void);

// 视觉纠偏专用接口
void Steering_SetVisionCorrection(float correction_deg);
float Steering_GetVisionCorrection(void);
void Steering_ApplyPIDOutput(float pid_output);

// 辅助函数
float Steering_AngleToPulse(float angle_deg);
float Steering_PulseToAngle(uint32_t pulse_us);

// 急停
void Steering_EmergencyStop(void);

#endif // STEERING_ACTUATOR_H
