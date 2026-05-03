#include "pid_controller.h"
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"

// 静态变量
static PID_Output_Mode_t output_mode = PID_OUTPUT_ANGLE;
static float last_correction = 0.0f;

// 自动调参相关
static bool auto_tune_active = false;
static float auto_tune_target = 0.0f;
static float auto_tune_kp = 0.0f;
static float auto_tune_ki = 0.0f;
static float auto_tune_kd = 0.0f;

void PID_Init(void) {
    // 使用默认参数初始化
    pid_controller.kp = PID_KP_DEFAULT;
    pid_controller.ki = PID_KI_DEFAULT;
    pid_controller.kd = PID_KD_DEFAULT;
    
    pid_controller.setpoint = TARGET_DEVIATION_CM;
    pid_controller.input = 0.0f;
    pid_controller.output = 0.0f;
    
    pid_controller.integral = 0.0f;
    pid_controller.last_error = 0.0f;
    pid_controller.derivative = 0.0f;
    
    pid_controller.output_max = PID_OUTPUT_MAX;
    pid_controller.output_min = PID_OUTPUT_MIN;
    pid_controller.integral_max = PID_INTEGRAL_MAX;
    pid_controller.dead_zone = PID_DEAD_ZONE;
    
    pid_controller.last_update_time = to_ms_since_boot(get_absolute_time());
    
    output_mode = PID_OUTPUT_ANGLE;
    last_correction = 0.0f;
    auto_tune_active = false;
}

void PID_Reset(void) {
    pid_controller.integral = 0.0f;
    pid_controller.last_error = 0.0f;
    pid_controller.derivative = 0.0f;
    pid_controller.output = 0.0f;
    pid_controller.last_update_time = to_ms_since_boot(get_absolute_time());
    last_correction = 0.0f;
}

// PID参数设置
void PID_SetTunings(float kp, float ki, float kd) {
    // 确保参数为非负值
    if (kp >= 0.0f) pid_controller.kp = kp;
    if (ki >= 0.0f) pid_controller.ki = ki;
    if (kd >= 0.0f) pid_controller.kd = kd;
}

void PID_GetTunings(float *kp, float *ki, float *kd) {
    if (kp != NULL) *kp = pid_controller.kp;
    if (ki != NULL) *ki = pid_controller.ki;
    if (kd != NULL) *kd = pid_controller.kd;
}

// 目标值设置
void PID_SetSetpoint(float setpoint) {
    pid_controller.setpoint = setpoint;
}

float PID_GetSetpoint(void) {
    return pid_controller.setpoint;
}

// 输出限制设置
void PID_SetOutputLimits(float min, float max) {
    if (min < max) {
        pid_controller.output_min = min;
        pid_controller.output_max = max;
    }
}

void PID_SetIntegralLimits(float max) {
    if (max >= 0.0f) {
        pid_controller.integral_max = max;
    }
}

void PID_SetDeadZone(float dead_zone) {
    if (dead_zone >= 0.0f) {
        pid_controller.dead_zone = dead_zone;
    }
}

// 核心计算函数 - 带时间补偿的PID计算
float PID_ComputeWithTime(float input, uint32_t delta_time_ms) {
    // 计算误差
    float error = pid_controller.setpoint - input;
    pid_controller.input = input;
    
    // 检查死区
    if (fabs(error) <= pid_controller.dead_zone) {
        // 在死区内，不进行修正
        pid_controller.output = 0.0f;
        pid_controller.last_error = error;
        return 0.0f;
    }
    
    // 转换时间为秒
    float dt = (float)delta_time_ms / 1000.0f;
    
    // 计算比例项
    float p_term = pid_controller.kp * error;
    
    // 计算积分项 (带抗积分饱和)
    pid_controller.integral += error * dt;
    
    // 积分项限制
    if (pid_controller.integral > pid_controller.integral_max) {
        pid_controller.integral = pid_controller.integral_max;
    } else if (pid_controller.integral < -pid_controller.integral_max) {
        pid_controller.integral = -pid_controller.integral_max;
    }
    
    float i_term = pid_controller.ki * pid_controller.integral;
    
    // 计算微分项
    float derivative = 0.0f;
    if (dt > 0.001f) {
        derivative = (error - pid_controller.last_error) / dt;
    }
    pid_controller.derivative = derivative;
    
    float d_term = pid_controller.kd * derivative;
    
    // 计算总输出
    float output = p_term + i_term + d_term;
    
    // 输出限制
    if (output > pid_controller.output_max) {
        output = pid_controller.output_max;
        // 抗积分饱和：如果输出饱和，停止积分累加
        if (error > 0 && pid_controller.ki > 0) {
            pid_controller.integral -= error * dt;
        }
    } else if (output < pid_controller.output_min) {
        output = pid_controller.output_min;
        // 抗积分饱和
        if (error < 0 && pid_controller.ki > 0) {
            pid_controller.integral -= error * dt;
        }
    }
    
    // 保存状态
    pid_controller.output = output;
    pid_controller.last_error = error;
    pid_controller.last_update_time = to_ms_since_boot(get_absolute_time());
    
    return output;
}

// 简化版PID计算（使用固定时间步长）
float PID_Compute(float input) {
    // 使用固定10ms的时间步长
    return PID_ComputeWithTime(input, 10);
}

// 状态获取
float PID_GetOutput(void) {
    return pid_controller.output;
}

float PID_GetError(void) {
    return pid_controller.last_error;
}

float PID_GetIntegral(void) {
    return pid_controller.integral;
}

float PID_GetDerivative(void) {
    return pid_controller.derivative;
}

bool PID_IsInDeadZone(void) {
    return fabs(pid_controller.last_error) <= pid_controller.dead_zone;
}

// 输出模式设置
void PID_SetOutputMode(PID_Output_Mode_t mode) {
    output_mode = mode;
}

PID_Output_Mode_t PID_GetOutputMode(void) {
    return output_mode;
}

// 行线纠偏专用函数
float PID_ComputeLineCorrection(float deviation_cm) {
    // 行线纠偏：偏差为正表示在中心右侧，需要向左修正
    // 偏差为负表示在中心左侧，需要向右修正
    
    // 计算时间差
    uint32_t now = to_ms_since_boot(get_absolute_time());
    uint32_t delta_time = now - pid_controller.last_update_time;
    if (delta_time > 1000) delta_time = 10;  // 防止时间差过大
    
    // 计算PID输出
    float correction = PID_ComputeWithTime(deviation_cm, delta_time);
    
    // 根据输出模式调整
    switch (output_mode) {
        case PID_OUTPUT_ANGLE:
            // 输出角度修正
            last_correction = correction;
            break;
            
        case PID_OUTPUT_DISTANCE:
            // 输出距离修正（根据当前速度换算）
            last_correction = correction;
            break;
            
        case PID_OUTPUT_PWM:
            // 输出PWM占空比（0-100%）
            // 将角度范围映射到PWM范围
            float pwm_range = 100.0f;
            float angle_range = pid_controller.output_max - pid_controller.output_min;
            if (angle_range > 0.0f) {
                last_correction = ((correction - pid_controller.output_min) / angle_range) * pwm_range;
                // 限制在0-100%
                if (last_correction > 100.0f) last_correction = 100.0f;
                if (last_correction < 0.0f) last_correction = 0.0f;
            }
            break;
    }
    
    // 更新导航数据中的视觉纠偏输出
    navigation_data.vision_correction = last_correction;
    
    return last_correction;
}

float PID_GetLastCorrection(void) {
    return last_correction;
}

// 自动调参功能（简化版 - 继电反馈法）
static uint32_t auto_tune_start_time = 0;
static float auto_tune_peak_1 = 0.0f;
static float auto_tune_peak_2 = 0.0f;
static uint8_t auto_tune_peak_count = 0;
static bool auto_tune_output_high = false;
static float auto_tune_d_step = 2.0f;
static float auto_tune_ku = 0.0f;
static float auto_tune_tu = 0.0f;

void PID_AutoTuneStart(float target_deviation) {
    auto_tune_active = true;
    auto_tune_target = target_deviation;
    auto_tune_start_time = to_ms_since_boot(get_absolute_time());
    auto_tune_peak_count = 0;
    auto_tune_peak_1 = 0.0f;
    auto_tune_peak_2 = 0.0f;
    auto_tune_output_high = false;
    auto_tune_ku = 0.0f;
    auto_tune_tu = 0.0f;
    
    // 重置PID状态
    PID_Reset();
    
    printf("[PID_AUTOTUNE] Auto-tune started. Target: %.2f\n", target_deviation);
}

void PID_AutoTuneStep(float input) {
    if (!auto_tune_active) return;
    
    // 计算误差
    float error = auto_tune_target - input;
    
    // 继电控制：根据误差方向切换输出
    if (error > 0) {
        if (!auto_tune_output_high) {
            // 从低到高
            auto_tune_peak_count++;
            
            if (auto_tune_peak_count == 1) {
                auto_tune_peak_1 = input;
            } else if (auto_tune_peak_count == 2) {
                auto_tune_peak_2 = input;
            }
        }
        auto_tune_output_high = true;
    } else {
        if (auto_tune_output_high) {
            // 从高到低
            auto_tune_peak_count++;
            
            if (auto_tune_peak_count == 1) {
                auto_tune_peak_1 = input;
            } else if (auto_tune_peak_count == 2) {
                auto_tune_peak_2 = input;
            }
        }
        auto_tune_output_high = false;
    }
    
    // 当收集到足够的峰值时，计算PID参数
    if (auto_tune_peak_count >= 3) {
        // 计算最终增益 (Ziegler-Nichols方法)
        // Ku = 4*d_step / (pi * amplitude)
        // Tu = 振荡周期
        
        float amplitude = fabs(auto_tune_peak_2 - auto_tune_peak_1) / 2.0f;
        
        if (amplitude > 0.01f) {
            auto_tune_ku = (4.0f * auto_tune_d_step) / (3.14159f * amplitude);
            
            // 简化计算：假设振荡周期
            auto_tune_tu = 0.5f;  // 假设0.5秒周期
            
            // Ziegler-Nichols PID参数
            auto_tune_kp = 0.6f * auto_tune_ku;
            auto_tune_ki = 2.0f * auto_tune_kp / auto_tune_tu;
            auto_tune_kd = auto_tune_kp * auto_tune_tu / 8.0f;
        }
        
        auto_tune_active = false;
        
        printf("[PID_AUTOTUNE] Auto-tune complete.\n");
        printf("[PID_AUTOTUNE] Ku: %.3f, Tu: %.3f\n", auto_tune_ku, auto_tune_tu);
        printf("[PID_AUTOTUNE] Recommended Kp: %.3f, Ki: %.3f, Kd: %.3f\n", 
               auto_tune_kp, auto_tune_ki, auto_tune_kd);
    }
}

bool PID_AutoTuneComplete(void) {
    return !auto_tune_active;
}

void PID_AutoTuneGetResults(float *kp, float *ki, float *kd) {
    if (kp != NULL) *kp = auto_tune_kp;
    if (ki != NULL) *ki = auto_tune_ki;
    if (kd != NULL) *kd = auto_tune_kd;
}
