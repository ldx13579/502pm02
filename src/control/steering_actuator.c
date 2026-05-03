#include "steering_actuator.h"
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"

// 全局变量
Steering_Actuator_t steering_actuator;

// 校准参数
static float cal_min_angle = STEERING_MIN_ANGLE;
static float cal_max_angle = STEERING_MAX_ANGLE;
static uint16_t cal_min_pulse = STEERING_MIN_US;
static uint16_t cal_max_pulse = STEERING_MAX_US;
static uint16_t cal_center_pulse = STEERING_CENTER_US;

// 错误信息
static char last_error[128] = "";

void Steering_Init(void) {
    // 清零结构体
    memset(&steering_actuator, 0, sizeof(Steering_Actuator_t));
    
    // 初始化默认参数
    steering_actuator.state = STEERING_STATE_INITIALIZING;
    steering_actuator.enabled = true;
    steering_actuator.mode = STEERING_MODE_SMOOTH;
    steering_actuator.smooth_rate = STEERING_SMOOTH_RATE;
    steering_actuator.dead_zone = STEERING_DEAD_ZONE;
    
    // 复位校准
    Steering_ResetCalibration();
    
    // 初始化PWM
    // 设置GPIO为PWM功能
    gpio_set_function(STEERING_PWM_PIN, GPIO_FUNC_PWM);
    
    // 获取PWM切片
    uint slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
    uint chan_num = pwm_gpio_to_channel(STEERING_PWM_PIN);
    
    // 设置PWM频率为50Hz (20ms周期)
    // 系统时钟为125MHz，分频系数为125，计数周期为20000
    // 125MHz / 125 = 1MHz = 1us每tick
    // 周期20000 ticks = 20ms = 50Hz
    pwm_set_clkdiv(slice_num, 125.0f);
    pwm_set_wrap(slice_num, 20000);
    
    // 初始化为中心位置
    steering_actuator.target_angle = 0.0f;
    steering_actuator.current_angle = 0.0f;
    steering_actuator.last_angle = 0.0f;
    steering_actuator.target_pulse_us = cal_center_pulse;
    steering_actuator.current_pulse_us = cal_center_pulse;
    
    // 设置初始PWM输出
    pwm_set_chan_level(slice_num, chan_num, cal_center_pulse);
    pwm_set_enabled(slice_num, true);
    
    // 更新时间戳
    steering_actuator.last_update_time = to_ms_since_boot(get_absolute_time());
    steering_actuator.state = STEERING_STATE_READY;
    
    printf("[STEERING] Actuator initialized\n");
    printf("[STEERING] PWM pin: %d, Frequency: %d Hz\n", STEERING_PWM_PIN, STEERING_PWM_FREQ);
    printf("[STEERING] Center pulse: %d us\n", cal_center_pulse);
    printf("[STEERING] Range: %.1f to %.1f degrees\n", cal_min_angle, cal_max_angle);
    printf("[STEERING] Smooth mode enabled\n");
}

void Steering_DeInit(void) {
    uint slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
    pwm_set_enabled(slice_num, false);
    
    steering_actuator.state = STEERING_STATE_IDLE;
    steering_actuator.enabled = false;
}

void Steering_Update(void) {
    if (!steering_actuator.enabled) {
        return;
    }
    
    if (steering_actuator.state != STEERING_STATE_READY && 
        steering_actuator.state != STEERING_STATE_MOVING) {
        return;
    }
    
    // 平滑模式下渐进过渡
    if (steering_actuator.mode == STEERING_MODE_SMOOTH) {
        // 计算当前角度与目标角度的差
        float angle_diff = steering_actuator.target_angle - steering_actuator.current_angle;
        
        // 检查死区
        if (fabs(angle_diff) <= steering_actuator.dead_zone) {
            // 在死区内，不进行修正
            steering_actuator.state = STEERING_STATE_READY;
            return;
        }
        
        // 使用指数滑动平均平滑过渡
        // current = current + (target - current) * rate
        float new_angle = steering_actuator.current_angle + 
                          angle_diff * steering_actuator.smooth_rate;
        
        // 限制范围
        if (new_angle > cal_max_angle) new_angle = cal_max_angle;
        if (new_angle < cal_min_angle) new_angle = cal_min_angle;
        
        // 更新当前角度
        steering_actuator.last_angle = steering_actuator.current_angle;
        steering_actuator.current_angle = new_angle;
        
        // 转换为脉冲宽度并输出
        uint16_t pulse_us = Steering_AngleToPulse(new_angle);
        steering_actuator.current_pulse_us = pulse_us;
        
        // 输出PWM
        uint slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
        uint chan_num = pwm_gpio_to_channel(STEERING_PWM_PIN);
        pwm_set_chan_level(slice_num, chan_num, pulse_us);
        
        // 检查是否还在移动中
        float remaining_diff = steering_actuator.target_angle - new_angle;
        if (fabs(remaining_diff) > 0.01f) {
            steering_actuator.state = STEERING_STATE_MOVING;
        } else {
            steering_actuator.state = STEERING_STATE_READY;
        }
    }
    
    // 更新时间戳
    steering_actuator.last_update_time = to_ms_since_boot(get_absolute_time());
}

// 角度控制（主接口 - PID输出写入此处）
void Steering_SetTargetAngle(float angle_deg) {
    if (!steering_actuator.enabled) {
        return;
    }
    
    // 限制角度范围
    if (angle_deg > cal_max_angle) {
        angle_deg = cal_max_angle;
    } else if (angle_deg < cal_min_angle) {
        angle_deg = cal_min_angle;
    }
    
    // 更新目标角度
    steering_actuator.target_angle = angle_deg;
    steering_actuator.target_pulse_us = Steering_AngleToPulse(angle_deg);
    
    // 直接模式立即更新
    if (steering_actuator.mode == STEERING_MODE_DIRECT) {
        steering_actuator.current_angle = angle_deg;
        steering_actuator.current_pulse_us = steering_actuator.target_pulse_us;
        
        // 输出PWM
        uint slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
        uint chan_num = pwm_gpio_to_channel(STEERING_PWM_PIN);
        pwm_set_chan_level(slice_num, chan_num, steering_actuator.target_pulse_us);
        
        steering_actuator.state = STEERING_STATE_READY;
    } else {
        steering_actuator.state = STEERING_STATE_MOVING;
    }
    
    // 更新导航数据
    navigation_data.vision_correction = angle_deg;
}

float Steering_GetTargetAngle(void) {
    return steering_actuator.target_angle;
}

float Steering_GetCurrentAngle(void) {
    return steering_actuator.current_angle;
}

// 脉冲宽度控制
void Steering_SetPulseWidth(uint16_t pulse_us) {
    if (!steering_actuator.enabled) {
        return;
    }
    
    // 限制脉冲宽度范围
    if (pulse_us > cal_max_pulse) pulse_us = cal_max_pulse;
    if (pulse_us < cal_min_pulse) pulse_us = cal_min_pulse;
    
    steering_actuator.current_pulse_us = pulse_us;
    steering_actuator.current_angle = Steering_PulseToAngle(pulse_us);
    
    // 输出PWM
    uint slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
    uint chan_num = pwm_gpio_to_channel(STEERING_PWM_PIN);
    pwm_set_chan_level(slice_num, chan_num, pulse_us);
}

uint16_t Steering_GetPulseWidth(void) {
    return steering_actuator.current_pulse_us;
}

// 角度到脉冲宽度转换
uint16_t Steering_AngleToPulse(float angle_deg) {
    // 线性转换
    float angle_range = cal_max_angle - cal_min_angle;
    if (angle_range < 0.01f) {
        return cal_center_pulse;
    }
    
    float pulse_range = (float)(cal_max_pulse - cal_min_pulse);
    float normalized_angle = (angle_deg - cal_min_angle) / angle_range;
    uint16_t pulse_us = cal_min_pulse + (uint16_t)(normalized_angle * pulse_range);
    
    // 限制范围
    if (pulse_us > cal_max_pulse) pulse_us = cal_max_pulse;
    if (pulse_us < cal_min_pulse) pulse_us = cal_min_pulse;
    
    return pulse_us;
}

// 脉冲宽度到角度转换
float Steering_PulseToAngle(uint16_t pulse_us) {
    float pulse_range = (float)(cal_max_pulse - cal_min_pulse);
    if (pulse_range < 1.0f) {
        return 0.0f;
    }
    
    float angle_range = cal_max_angle - cal_min_angle;
    float normalized_pulse = (float)(pulse_us - cal_min_pulse) / pulse_range;
    float angle_deg = cal_min_angle + normalized_pulse * angle_range;
    
    // 限制范围
    if (angle_deg > cal_max_angle) angle_deg = cal_max_angle;
    if (angle_deg < cal_min_angle) angle_deg = cal_min_angle;
    
    return angle_deg;
}

// 模式设置
void Steering_SetMode(Steering_Mode_t mode) {
    steering_actuator.mode = mode;
}

Steering_Mode_t Steering_GetMode(void) {
    return steering_actuator.mode;
}

void Steering_EnableSmoothTransition(bool enable) {
    steering_actuator.mode = enable ? STEERING_MODE_SMOOTH : STEERING_MODE_DIRECT;
}

// 平滑参数设置
void Steering_SetSmoothRate(float rate) {
    if (rate > 0.0f && rate <= 1.0f) {
        steering_actuator.smooth_rate = rate;
    }
}

float Steering_GetSmoothRate(void) {
    return steering_actuator.smooth_rate;
}

void Steering_SetDeadZone(float dead_zone) {
    if (dead_zone >= 0.0f) {
        steering_actuator.dead_zone = dead_zone;
    }
}

float Steering_GetDeadZone(void) {
    return steering_actuator.dead_zone;
}

// 紧急停止和中心复位
void Steering_Center(void) {
    Steering_SetTargetAngle(0.0f);
    
    // 直接模式下立即设置
    if (steering_actuator.mode == STEERING_MODE_DIRECT) {
        steering_actuator.current_angle = 0.0f;
        steering_actuator.target_angle = 0.0f;
        steering_actuator.current_pulse_us = cal_center_pulse;
        
        uint slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
        uint chan_num = pwm_gpio_to_channel(STEERING_PWM_PIN);
        pwm_set_chan_level(slice_num, chan_num, cal_center_pulse);
    }
    
    printf("[STEERING] Centered\n");
}

void Steering_Stop(void) {
    // 保持当前位置
    steering_actuator.target_angle = steering_actuator.current_angle;
    steering_actuator.state = STEERING_STATE_READY;
}

void Steering_Enable(bool enable) {
    steering_actuator.enabled = enable;
    
    if (!enable) {
        steering_actuator.state = STEERING_STATE_IDLE;
    } else if (steering_actuator.state == STEERING_STATE_IDLE) {
        steering_actuator.state = STEERING_STATE_READY;
    }
}

bool Steering_IsEnabled(void) {
    return steering_actuator.enabled;
}

// 状态获取
Steering_State_t Steering_GetState(void) {
    return steering_actuator.state;
}

const char* Steering_GetLastError(void) {
    return last_error;
}

bool Steering_IsMoving(void) {
    return steering_actuator.state == STEERING_STATE_MOVING;
}

// 校准功能
void Steering_SetCalibration(float min_angle, float min_pulse,
                              float max_angle, float max_pulse,
                              float center_pulse) {
    cal_min_angle = min_angle;
    cal_max_angle = max_angle;
    cal_min_pulse = (uint16_t)min_pulse;
    cal_max_pulse = (uint16_t)max_pulse;
    cal_center_pulse = (uint16_t)center_pulse;
    
    printf("[STEERING] Calibration updated:\n");
    printf("[STEERING]   Min: %.1f deg = %d us\n", min_angle, (uint16_t)min_pulse);
    printf("[STEERING]   Max: %.1f deg = %d us\n", max_angle, (uint16_t)max_pulse);
    printf("[STEERING]   Center: %d us\n", (uint16_t)center_pulse);
}

void Steering_ResetCalibration(void) {
    cal_min_angle = STEERING_MIN_ANGLE;
    cal_max_angle = STEERING_MAX_ANGLE;
    cal_min_pulse = STEERING_MIN_US;
    cal_max_pulse = STEERING_MAX_US;
    cal_center_pulse = STEERING_CENTER_US;
}
