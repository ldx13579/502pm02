#ifndef STEERING_ACTUATOR_H
#define STEERING_ACTUATOR_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 转向状态
typedef enum {
    STEERING_STATE_IDLE,
    STEERING_STATE_INITIALIZING,
    STEERING_STATE_READY,
    STEERING_STATE_MOVING,
    STEERING_STATE_ERROR
} Steering_State_t;

// 转向模式
typedef enum {
    STEERING_MODE_DIRECT,      // 直接模式（立即设置）
    STEERING_MODE_SMOOTH       // 平滑模式（渐进过渡）
} Steering_Mode_t;

// 转向数据结构
typedef struct {
    float target_angle;        // 目标角度 (度)
    float current_angle;       // 当前角度 (度)
    float last_angle;          // 上次角度 (度)
    
    uint16_t current_pulse_us; // 当前脉冲宽度 (微秒)
    uint16_t target_pulse_us;  // 目标脉冲宽度
    
    bool enabled;              // 是否启用
    Steering_State_t state;    // 状态
    Steering_Mode_t mode;      // 模式
    
    uint32_t last_update_time; // 上次更新时间
    float smooth_rate;         // 平滑速率
    float dead_zone;           // 死区
} Steering_Actuator_t;

// 全局变量声明
extern Steering_Actuator_t steering_actuator;

// 函数声明
void Steering_Init(void);
void Steering_DeInit(void);
void Steering_Update(void);

// 角度控制（主接口 - PID输出写入此处）
void Steering_SetTargetAngle(float angle_deg);
float Steering_GetTargetAngle(void);
float Steering_GetCurrentAngle(void);

// 脉冲宽度控制（底层接口）
void Steering_SetPulseWidth(uint16_t pulse_us);
uint16_t Steering_GetPulseWidth(void);
uint16_t Steering_AngleToPulse(float angle_deg);
float Steering_PulseToAngle(uint16_t pulse_us);

// 模式设置
void Steering_SetMode(Steering_Mode_t mode);
Steering_Mode_t Steering_GetMode(void);
void Steering_EnableSmoothTransition(bool enable);

// 平滑参数设置
void Steering_SetSmoothRate(float rate);
float Steering_GetSmoothRate(void);
void Steering_SetDeadZone(float dead_zone);
float Steering_GetDeadZone(void);

// 紧急停止和中心复位
void Steering_Center(void);
void Steering_Stop(void);
void Steering_Enable(bool enable);
bool Steering_IsEnabled(void);

// 状态获取
Steering_State_t Steering_GetState(void);
const char* Steering_GetLastError(void);
bool Steering_IsMoving(void);

// 校准功能
void Steering_SetCalibration(float min_angle, float min_pulse,
                              float max_angle, float max_pulse,
                              float center_pulse);
void Steering_ResetCalibration(void);

#endif // STEERING_ACTUATOR_H
