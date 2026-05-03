#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// 电机方向定义
typedef enum {
    MOTOR_DIR_CW = 0,   // 顺时针
    MOTOR_DIR_CCW = 1    // 逆时针
} Motor_Direction_t;

// 电机状态
typedef enum {
    MOTOR_STATE_IDLE,
    MOTOR_STATE_ACCELERATING,
    MOTOR_STATE_CONSTANT,
    MOTOR_STATE_DECELERATING
} Motor_State_t;

// 电机配置结构
typedef struct {
    uint8_t step_pin;
    uint8_t dir_pin;
    uint8_t enable_pin;
    uint16_t steps_per_rev;
    uint8_t microsteps;
    bool enabled;
} Stepper_Motor_t;

// 全局电机实例
extern Stepper_Motor_t main_motor;    // 主播种电机
extern Stepper_Motor_t aux_motor;     // 辅助补种电机

// 函数声明
void Stepper_Init(void);
void Stepper_MotorInit(Stepper_Motor_t *motor, uint8_t step_pin, uint8_t dir_pin, 
                       uint8_t enable_pin, uint16_t steps_per_rev, uint8_t microsteps);
void Stepper_Enable(Stepper_Motor_t *motor);
void Stepper_Disable(Stepper_Motor_t *motor);
void Stepper_SetDirection(Stepper_Motor_t *motor, Motor_Direction_t dir);
void Stepper_Step(Stepper_Motor_t *motor);
void Stepper_Steps(Stepper_Motor_t *motor, int32_t steps, uint32_t delay_us);
void Stepper_Revolutions(Stepper_Motor_t *motor, float revolutions, uint32_t delay_us);
void Stepper_Angle(Stepper_Motor_t *motor, float angle_degrees, uint32_t delay_us);

// 高精度带加速的步进控制
void Stepper_MoveWithAcceleration(Stepper_Motor_t *motor, int32_t steps, 
                                   uint32_t start_speed_rpm, uint32_t max_speed_rpm, 
                                   uint32_t acceleration);

// 计算步数
int32_t Stepper_CalculateSteps(Stepper_Motor_t *motor, float distance_cm, float wheel_diameter_cm);
float Stepper_CalculateDelayUs(float speed_cm_per_s, float wheel_diameter_cm, 
                                uint16_t steps_per_rev, uint8_t microsteps);

#endif // STEPPER_H
