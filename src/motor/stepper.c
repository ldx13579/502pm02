#include "stepper.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"

// 全局电机实例
Stepper_Motor_t main_motor;
Stepper_Motor_t aux_motor;

// 圆周率常量
#ifndef PI
#define PI 3.14159265358979323846
#endif

void Stepper_Init(void) {
    // 初始化主播种电机
    Stepper_MotorInit(&main_motor, 
                       STEPPER_STEP_PIN, 
                       STEPPER_DIR_PIN, 
                       STEPPER_ENABLE_PIN,
                       STEPS_PER_REVOLUTION,
                       MICROSTEPS);
    
    // 初始化辅助补种电机
    Stepper_MotorInit(&aux_motor, 
                       AUX_STEP_PIN, 
                       AUX_DIR_PIN, 
                       AUX_ENABLE_PIN,
                       STEPS_PER_REVOLUTION,
                       MICROSTEPS);
    
    // 初始禁用电机以节省电力
    Stepper_Disable(&main_motor);
    Stepper_Disable(&aux_motor);
}

void Stepper_MotorInit(Stepper_Motor_t *motor, uint8_t step_pin, uint8_t dir_pin, 
                       uint8_t enable_pin, uint16_t steps_per_rev, uint8_t microsteps) {
    if (motor == NULL) {
        return;
    }
    
    // 设置引脚
    motor->step_pin = step_pin;
    motor->dir_pin = dir_pin;
    motor->enable_pin = enable_pin;
    motor->steps_per_rev = steps_per_rev;
    motor->microsteps = microsteps;
    motor->enabled = false;
    
    // 初始化GPIO引脚
    gpio_init(step_pin);
    gpio_set_dir(step_pin, GPIO_OUT);
    gpio_put(step_pin, 0);
    
    gpio_init(dir_pin);
    gpio_set_dir(dir_pin, GPIO_OUT);
    gpio_put(dir_pin, 0);
    
    gpio_init(enable_pin);
    gpio_set_dir(enable_pin, GPIO_OUT);
    gpio_put(enable_pin, 1);  // A4988 ENABLE引脚高电平禁用
}

void Stepper_Enable(Stepper_Motor_t *motor) {
    if (motor == NULL) {
        return;
    }
    
    gpio_put(motor->enable_pin, 0);  // 低电平启用
    motor->enabled = true;
}

void Stepper_Disable(Stepper_Motor_t *motor) {
    if (motor == NULL) {
        return;
    }
    
    gpio_put(motor->enable_pin, 1);  // 高电平禁用
    motor->enabled = false;
}

void Stepper_SetDirection(Stepper_Motor_t *motor, Motor_Direction_t dir) {
    if (motor == NULL) {
        return;
    }
    
    gpio_put(motor->dir_pin, dir);
}

void Stepper_Step(Stepper_Motor_t *motor) {
    if (motor == NULL || !motor->enabled) {
        return;
    }
    
    // 产生一个步进脉冲
    gpio_put(motor->step_pin, 1);
    sleep_us(2);  // 最小脉冲宽度
    gpio_put(motor->step_pin, 0);
}

void Stepper_Steps(Stepper_Motor_t *motor, int32_t steps, uint32_t delay_us) {
    if (motor == NULL || steps == 0) {
        return;
    }
    
    // 确保电机已启用
    if (!motor->enabled) {
        Stepper_Enable(motor);
    }
    
    // 设置方向
    Motor_Direction_t dir = (steps > 0) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    Stepper_SetDirection(motor, dir);
    
    // 取绝对步数
    int32_t abs_steps = (steps < 0) ? -steps : steps;
    
    // 执行步进
    for (int32_t i = 0; i < abs_steps; i++) {
        Stepper_Step(motor);
        if (delay_us > 0) {
            sleep_us(delay_us);
        }
    }
}

void Stepper_Revolutions(Stepper_Motor_t *motor, float revolutions, uint32_t delay_us) {
    if (motor == NULL) {
        return;
    }
    
    // 计算总步数
    int32_t total_steps = (int32_t)(revolutions * motor->steps_per_rev * motor->microsteps);
    
    Stepper_Steps(motor, total_steps, delay_us);
}

void Stepper_Angle(Stepper_Motor_t *motor, float angle_degrees, uint32_t delay_us) {
    if (motor == NULL) {
        return;
    }
    
    // 计算对应的转数
    float revolutions = angle_degrees / 360.0f;
    
    Stepper_Revolutions(motor, revolutions, delay_us);
}

void Stepper_MoveWithAcceleration(Stepper_Motor_t *motor, int32_t steps, 
                                   uint32_t start_speed_rpm, uint32_t max_speed_rpm, 
                                   uint32_t acceleration) {
    if (motor == NULL || steps == 0) {
        return;
    }
    
    // 确保电机已启用
    if (!motor->enabled) {
        Stepper_Enable(motor);
    }
    
    // 设置方向
    Motor_Direction_t dir = (steps > 0) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    Stepper_SetDirection(motor, dir);
    
    int32_t abs_steps = (steps < 0) ? -steps : steps;
    
    // 计算速度参数
    float start_delay_us = 60.0f * 1000000.0f / (start_speed_rpm * motor->steps_per_rev * motor->microsteps);
    float max_delay_us = 60.0f * 1000000.0f / (max_speed_rpm * motor->steps_per_rev * motor->microsteps);
    
    // 计算加速所需步数
    float speed_diff = max_speed_rpm - start_speed_rpm;
    int32_t accel_steps = (int32_t)((speed_diff * speed_diff) / (2.0f * acceleration));
    
    // 如果总步数不足以完成加速和减速
    if (accel_steps * 2 > abs_steps) {
        accel_steps = abs_steps / 2;
    }
    
    // 加速阶段
    float current_delay = start_delay_us;
    float delay_step = (start_delay_us - max_delay_us) / accel_steps;
    
    for (int32_t i = 0; i < accel_steps; i++) {
        Stepper_Step(motor);
        sleep_us((uint32_t)current_delay);
        current_delay -= delay_step;
        if (current_delay < max_delay_us) {
            current_delay = max_delay_us;
        }
    }
    
    // 匀速阶段
    int32_t constant_steps = abs_steps - 2 * accel_steps;
    for (int32_t i = 0; i < constant_steps; i++) {
        Stepper_Step(motor);
        sleep_us((uint32_t)max_delay_us);
    }
    
    // 减速阶段
    current_delay = max_delay_us;
    for (int32_t i = 0; i < accel_steps; i++) {
        Stepper_Step(motor);
        sleep_us((uint32_t)current_delay);
        current_delay += delay_step;
        if (current_delay > start_delay_us) {
            current_delay = start_delay_us;
        }
    }
}

int32_t Stepper_CalculateSteps(Stepper_Motor_t *motor, float distance_cm, float wheel_diameter_cm) {
    if (motor == NULL || wheel_diameter_cm <= 0.0f) {
        return 0;
    }
    
    // 计算轮子周长
    float circumference = PI * wheel_diameter_cm;
    
    // 计算需要的转数
    float revolutions = distance_cm / circumference;
    
    // 计算总步数
    int32_t steps = (int32_t)(revolutions * motor->steps_per_rev * motor->microsteps);
    
    return steps;
}

float Stepper_CalculateDelayUs(float speed_cm_per_s, float wheel_diameter_cm, 
                                uint16_t steps_per_rev, uint8_t microsteps) {
    if (speed_cm_per_s <= 0.0f || wheel_diameter_cm <= 0.0f) {
        return 1000.0f;  // 默认延迟
    }
    
    // 计算轮子周长
    float circumference = PI * wheel_diameter_cm;
    
    // 计算每秒转数
    float rps = speed_cm_per_s / circumference;
    
    // 计算每秒需要的步数
    float steps_per_second = rps * steps_per_rev * microsteps;
    
    // 计算每步的延迟时间 (微秒)
    float delay_us = 1000000.0f / steps_per_second;
    
    return delay_us;
}
