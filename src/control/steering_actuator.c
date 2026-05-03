#include "steering_actuator.h"
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"

// 圆周率
#ifndef PI
#define PI 3.14159265358979323846
#endif

// 静态变量
static Steering_Mode_t steering_mode = STEERING_MODE_MANUAL;
static float vision_correction = 0.0f;
static absolute_time_t last_update_time;

// PWM配置
static uint pwm_slice_num = 0;
static uint pwm_chan = 0;
static bool pwm_initialized = false;

// 转向执行器全局实例
Steering_Actuator_t steering_actuator;

// 辅助函数：角度限制
static float clamp_angle(float angle) {
    if (angle > steering_actuator.max_left_angle) {
        return steering_actuator.max_left_angle;
    }
    if (angle < steering_actuator.max_right_angle) {
        return steering_actuator.max_right_angle;
    }
    return angle;
}

// 初始化PWM
static void steering_init_pwm(void) {
    // 配置PWM引脚
    gpio_set_function(STEERING_PWM_PIN, GPIO_FUNC_PWM);
    
    // 获取PWM切片和通道
    pwm_slice_num = pwm_gpio_to_slice_num(STEERING_PWM_PIN);
    pwm_chan = pwm_gpio_to_channel(STEERING_PWM_PIN);
    
    // 配置PWM频率 (约50Hz，适用于舵机)
    // 系统时钟125MHz，分频=256，周期=39062，频率=125e6/256/39062 ≈ 12.5Hz
    // 调整为50Hz：周期=125e6/64/39062 ≈ 50Hz
    
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, 64.0f);
    pwm_config_set_wrap(&config, 39061);  // 约50Hz
    
    pwm_init(pwm_slice_num, &config, false);
    
    // 设置中心位置
    uint32_t center_count = (STEERING_CENTER_US * 125000000) / (64 * 1000000);
    pwm_set_chan_level(pwm_slice_num, pwm_chan, center_count);
    
    pwm_set_enabled(pwm_slice_num, true);
    
    pwm_initialized = true;
    
    printf("[STEERING] PWM initialized. Slice=%d, Channel=%d\n", pwm_slice_num, pwm_chan);
}

// 设置PWM脉宽
static void steering_set_pwm(uint32_t pulse_us) {
    if (!pwm_initialized) {
        return;
    }
    
    // 限制脉宽范围
    if (pulse_us > STEERING_MAX_LEFT_US) {
        pulse_us = STEERING_MAX_LEFT_US;
    }
    if (pulse_us < STEERING_MAX_RIGHT_US) {
        pulse_us = STEERING_MAX_RIGHT_US;
    }
    
    // 计算PWM计数器值
    // 公式：count = pulse_us * 125e6 / (clkdiv * 1e6)
    // 这里clkdiv=64
    uint32_t count = (pulse_us * 125000000) / (64 * 1000000);
    
    pwm_set_chan_level(pwm_slice_num, pwm_chan, count);
}

void Steering_Init(void) {
    // 初始化转向执行器结构体
    memset(&steering_actuator, 0, sizeof(Steering_Actuator_t));
    
    steering_actuator.state = STEERING_STATE_INITIALIZING;
    
    // 设置默认参数
    steering_actuator.max_left_angle = STEERING_MAX_ANGLE;
    steering_actuator.max_right_angle = STEERING_MIN_ANGLE;
    steering_actuator.smoothing_factor = STEERING_SMOOTHING;
    
    steering_actuator.center_pulse_us = STEERING_CENTER_US;
    steering_actuator.max_left_pulse_us = STEERING_MAX_LEFT_US;
    steering_actuator.max_right_pulse_us = STEERING_MAX_RIGHT_US;
    
    // 初始化寄存器
    steering_actuator.reg_target_angle = 0.0f;
    steering_actuator.reg_current_angle = 0.0f;
    steering_actuator.reg_enable = 0;
    steering_actuator.reg_status = 0;
    steering_actuator.reg_max_left = STEERING_MAX_ANGLE;
    steering_actuator.reg_max_right = STEERING_MIN_ANGLE;
    steering_actuator.reg_kp = 2.0f;
    steering_actuator.reg_ki = 0.1f;
    steering_actuator.reg_kd = 0.5f;
    
    // 初始化PWM
    steering_init_pwm();
    
    // 初始化使能引脚
    gpio_init(STEERING_ENABLE_PIN);
    gpio_set_dir(STEERING_ENABLE_PIN, GPIO_OUT);
    gpio_put(STEERING_ENABLE_PIN, 0);  // 默认禁用
    
    // 设置中心位置
    Steering_Center();
    
    last_update_time = get_absolute_time();
    steering_mode = STEERING_MODE_MANUAL;
    vision_correction = 0.0f;
    
    steering_actuator.state = STEERING_STATE_READY;
    steering_actuator.enabled = false;
    steering_actuator.at_target = true;
    
    printf("[STEERING] Steering actuator initialized\n");
    printf("[STEERING]   Center pulse: %d us\n", steering_actuator.center_pulse_us);
    printf("[STEERING]   Max left:   %d us (%.1f deg)\n", 
           steering_actuator.max_left_pulse_us, steering_actuator.max_left_angle);
    printf("[STEERING]   Max right:  %d us (%.1f deg)\n", 
           steering_actuator.max_right_pulse_us, steering_actuator.max_right_angle);
}

void Steering_Update(void) {
    if (steering_actuator.state == STEERING_STATE_ERROR) {
        return;
    }
    
    if (!steering_actuator.enabled) {
        return;
    }
    
    absolute_time_t now = get_absolute_time();
    int64_t time_diff_us = absolute_time_diff_us(last_update_time, now);
    
    // 每10ms更新一次
    if (time_diff_us < 10000) {
        return;
    }
    
    last_update_time = now;
    
    // 平滑过渡到目标角度
    if (fabs(steering_actuator.current_angle - steering_actuator.target_angle) > 0.01f) {
        // 应用平滑因子
        float delta = steering_actuator.target_angle - steering_actuator.current_angle;
        float smoothed_delta = delta * steering_actuator.smoothing_factor;
        
        steering_actuator.last_angle = steering_actuator.current_angle;
        steering_actuator.current_angle += smoothed_delta;
        
        // 限制角度范围
        steering_actuator.current_angle = clamp_angle(steering_actuator.current_angle);
        
        // 更新PWM输出
        uint32_t pulse_us = (uint32_t)Steering_AngleToPulse(steering_actuator.current_angle);
        steering_set_pwm(pulse_us);
        
        steering_actuator.state = STEERING_STATE_MOVING;
        steering_actuator.at_target = false;
        steering_actuator.status_flags |= STEERING_STATUS_MOVING;
    } else {
        // 已经到达目标
        steering_actuator.at_target = true;
        steering_actuator.state = STEERING_STATE_AT_TARGET;
        steering_actuator.status_flags &= ~STEERING_STATUS_MOVING;
        steering_actuator.status_flags |= STEERING_STATUS_AT_TARGET;
    }
    
    // 更新寄存器
    steering_actuator.reg_current_angle = steering_actuator.current_angle;
    steering_actuator.reg_target_angle = steering_actuator.target_angle;
    steering_actuator.reg_status = steering_actuator.status_flags;
}

// 使能/禁用
void Steering_Enable(void) {
    steering_actuator.enabled = true;
    steering_actuator.reg_enable = 1;
    steering_actuator.status_flags |= STEERING_STATUS_ENABLED;
    gpio_put(STEERING_ENABLE_PIN, 1);
    
    printf("[STEERING] Steering enabled\n");
}

void Steering_Disable(void) {
    steering_actuator.enabled = false;
    steering_actuator.reg_enable = 0;
    steering_actuator.status_flags &= ~STEERING_STATUS_ENABLED;
    gpio_put(STEERING_ENABLE_PIN, 0);
    
    // 回到中心位置
    Steering_Center();
    
    printf("[STEERING] Steering disabled\n");
}

bool Steering_IsEnabled(void) {
    return steering_actuator.enabled;
}

// 角度控制
void Steering_SetTargetAngle(float angle_deg) {
    // 限制目标角度范围
    angle_deg = clamp_angle(angle_deg);
    
    steering_actuator.target_angle = angle_deg;
    steering_actuator.reg_target_angle = angle_deg;
    steering_actuator.at_target = false;
    steering_actuator.status_flags &= ~STEERING_STATUS_AT_TARGET;
}

float Steering_GetTargetAngle(void) {
    return steering_actuator.target_angle;
}

float Steering_GetCurrentAngle(void) {
    return steering_actuator.current_angle;
}

void Steering_Center(void) {
    Steering_SetTargetAngle(0.0f);
    
    // 直接设置PWM到中心位置
    steering_set_pwm(steering_actuator.center_pulse_us);
    steering_actuator.current_angle = 0.0f;
    steering_actuator.last_angle = 0.0f;
    steering_actuator.at_target = true;
}

// 直接控制
void Steering_SetDirection(Steering_Direction_t direction, float angle_deg) {
    float target_angle = 0.0f;
    
    switch (direction) {
        case STEERING_LEFT:
            target_angle = fabs(angle_deg);
            if (target_angle > steering_actuator.max_left_angle) {
                target_angle = steering_actuator.max_left_angle;
            }
            break;
            
        case STEERING_RIGHT:
            target_angle = -fabs(angle_deg);
            if (target_angle < steering_actuator.max_right_angle) {
                target_angle = steering_actuator.max_right_angle;
            }
            break;
            
        case STEERING_CENTER:
        default:
            target_angle = 0.0f;
            break;
    }
    
    Steering_SetTargetAngle(target_angle);
}

void Steering_SetRawPWM(uint32_t pulse_us) {
    // 直接设置PWM脉宽，绕过平滑控制
    steering_set_pwm(pulse_us);
    
    // 更新当前角度
    steering_actuator.current_angle = Steering_PulseToAngle(pulse_us);
    steering_actuator.target_angle = steering_actuator.current_angle;
}

// 寄存器接口
float Steering_ReadRegister(uint8_t reg_address) {
    switch (reg_address) {
        case STEERING_REG_TARGET_ANGLE:
            return steering_actuator.reg_target_angle;
        case STEERING_REG_CURRENT_ANGLE:
            return steering_actuator.reg_current_angle;
        case STEERING_REG_MAX_LEFT:
            return steering_actuator.reg_max_left;
        case STEERING_REG_MAX_RIGHT:
            return steering_actuator.reg_max_right;
        case STEERING_REG_KP:
            return steering_actuator.reg_kp;
        case STEERING_REG_KI:
            return steering_actuator.reg_ki;
        case STEERING_REG_KD:
            return steering_actuator.reg_kd;
        default:
            return 0.0f;
    }
}

void Steering_WriteRegister(uint8_t reg_address, float value) {
    switch (reg_address) {
        case STEERING_REG_TARGET_ANGLE:
            Steering_SetTargetAngle(value);
            break;
        case STEERING_REG_MAX_LEFT:
            steering_actuator.reg_max_left = value;
            steering_actuator.max_left_angle = value;
            break;
        case STEERING_REG_MAX_RIGHT:
            steering_actuator.reg_max_right = value;
            steering_actuator.max_right_angle = value;
            break;
        case STEERING_REG_KP:
            steering_actuator.reg_kp = value;
            break;
        case STEERING_REG_KI:
            steering_actuator.reg_ki = value;
            break;
        case STEERING_REG_KD:
            steering_actuator.reg_kd = value;
            break;
        default:
            break;
    }
}

void Steering_WriteRegisterU8(uint8_t reg_address, uint8_t value) {
    switch (reg_address) {
        case STEERING_REG_ENABLE:
            if (value != 0) {
                Steering_Enable();
            } else {
                Steering_Disable();
            }
            break;
        default:
            break;
    }
}

// 状态获取
Steering_State_t Steering_GetState(void) {
    return steering_actuator.state;
}

bool Steering_IsAtTarget(void) {
    return steering_actuator.at_target;
}

bool Steering_IsMoving(void) {
    return (steering_actuator.status_flags & STEERING_STATUS_MOVING) != 0;
}

uint8_t Steering_GetStatusFlags(void) {
    return steering_actuator.status_flags;
}

// 校准
void Steering_Calibrate(void) {
    printf("[STEERING] Starting calibration...\n");
    
    // 中心位置
    Steering_Center();
    sleep_ms(1000);
    
    // 记录中心脉宽
    printf("[STEERING] Center position recorded\n");
    
    // 左极限
    Steering_SetTargetAngle(STEERING_MAX_ANGLE);
    sleep_ms(1000);
    printf("[STEERING] Left limit position recorded\n");
    
    // 右极限
    Steering_SetTargetAngle(STEERING_MIN_ANGLE);
    sleep_ms(1000);
    printf("[STEERING] Right limit position recorded\n");
    
    // 回到中心
    Steering_Center();
    
    printf("[STEERING] Calibration complete\n");
}

void Steering_SetLimits(float max_left_deg, float max_right_deg) {
    if (max_left_deg > 0.0f) {
        steering_actuator.max_left_angle = max_left_deg;
        steering_actuator.reg_max_left = max_left_deg;
    }
    
    if (max_right_deg < 0.0f) {
        steering_actuator.max_right_angle = max_right_deg;
        steering_actuator.reg_max_right = max_right_deg;
    }
}

void Steering_SetCenterPulse(uint32_t pulse_us) {
    steering_actuator.center_pulse_us = pulse_us;
}

void Steering_SetMaxLeftPulse(uint32_t pulse_us) {
    steering_actuator.max_left_pulse_us = pulse_us;
}

void Steering_SetMaxRightPulse(uint32_t pulse_us) {
    steering_actuator.max_right_pulse_us = pulse_us;
}

// 平滑控制
void Steering_SetSmoothing(float smoothing) {
    if (smoothing >= 0.01f && smoothing <= 1.0f) {
        steering_actuator.smoothing_factor = smoothing;
    }
}

float Steering_GetSmoothing(void) {
    return steering_actuator.smoothing_factor;
}

// 模式控制
void Steering_SetMode(Steering_Mode_t mode) {
    steering_mode = mode;
    
    const char *mode_str = "UNKNOWN";
    switch (mode) {
        case STEERING_MODE_MANUAL:
            mode_str = "MANUAL";
            break;
        case STEERING_MODE_AUTO:
            mode_str = "AUTO";
            break;
        case STEERING_MODE_VISION:
            mode_str = "VISION";
            break;
        case STEERING_MODE_GPS:
            mode_str = "GPS";
            break;
    }
    
    printf("[STEERING] Mode changed to: %s\n", mode_str);
}

Steering_Mode_t Steering_GetMode(void) {
    return steering_mode;
}

// 视觉纠偏专用接口
void Steering_SetVisionCorrection(float correction_deg) {
    vision_correction = correction_deg;
    
    // 如果是视觉模式，应用纠偏
    if (steering_mode == STEERING_MODE_VISION && steering_actuator.enabled) {
        Steering_SetTargetAngle(correction_deg);
    }
}

float Steering_GetVisionCorrection(void) {
    return vision_correction;
}

void Steering_ApplyPIDOutput(float pid_output) {
    // PID输出是角度修正量
    // 应用到转向目标角度
    
    if (!steering_actuator.enabled) {
        return;
    }
    
    // PID输出限制
    if (pid_output > steering_actuator.max_left_angle) {
        pid_output = steering_actuator.max_left_angle;
    }
    if (pid_output < steering_actuator.max_right_angle) {
        pid_output = steering_actuator.max_right_angle;
    }
    
    // 写入目标角度寄存器
    Steering_WriteRegister(STEERING_REG_TARGET_ANGLE, pid_output);
    
    printf("[STEERING] Applied PID output: %.2f deg\n", pid_output);
}

// 辅助函数
float Steering_AngleToPulse(float angle_deg) {
    // 角度到脉宽的线性转换
    // 假设：
    // 0度 = 1500us (中心)
    // +15度 = 2000us (左)
    // -15度 = 1000us (右)
    
    float angle_range = steering_actuator.max_left_angle - steering_actuator.max_right_angle;
    float pulse_range = (float)steering_actuator.max_left_pulse_us - (float)steering_actuator.max_right_pulse_us;
    
    if (angle_range < 0.01f) {
        return (float)steering_actuator.center_pulse_us;
    }
    
    // 从角度范围映射到脉宽范围
    float normalized_angle = (angle_deg - steering_actuator.max_right_angle) / angle_range;
    float pulse = (float)steering_actuator.max_right_pulse_us + normalized_angle * pulse_range;
    
    return pulse;
}

float Steering_PulseToAngle(uint32_t pulse_us) {
    // 脉宽到角度的线性转换
    
    float angle_range = steering_actuator.max_left_angle - steering_actuator.max_right_angle;
    float pulse_range = (float)steering_actuator.max_left_pulse_us - (float)steering_actuator.max_right_pulse_us;
    
    if (pulse_range < 0.01f) {
        return 0.0f;
    }
    
    // 从脉宽范围映射到角度范围
    float normalized_pulse = ((float)pulse_us - (float)steering_actuator.max_right_pulse_us) / pulse_range;
    float angle = steering_actuator.max_right_angle + normalized_pulse * angle_range;
    
    return angle;
}

// 急停
void Steering_EmergencyStop(void) {
    steering_actuator.state = STEERING_STATE_ERROR;
    steering_actuator.enabled = false;
    steering_actuator.status_flags |= STEERING_STATUS_FAULT;
    
    // 禁用PWM输出
    pwm_set_enabled(pwm_slice_num, false);
    gpio_put(STEERING_ENABLE_PIN, 0);
    
    printf("[STEERING] EMERGENCY STOP!\n");
}
