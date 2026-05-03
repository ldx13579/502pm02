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

// 自动调参功能（完整继电反馈法 - 测量实际振荡周期）
#define MAX_AUTO_TUNE_PEAKS 10

static uint32_t auto_tune_start_time = 0;
static float auto_tune_peak_values[MAX_AUTO_TUNE_PEAKS];
static uint32_t auto_tune_peak_times[MAX_AUTO_TUNE_PEAKS];
static uint8_t auto_tune_peak_count = 0;
static bool auto_tune_output_high = false;
static float auto_tune_d_step = 2.0f;
static float auto_tune_ku = 0.0f;
static float auto_tune_tu = 0.0f;

// 峰值检测相关
static float auto_tune_last_input = 0.0f;
static bool auto_tune_finding_positive_peak = true;
static float auto_tune_current_peak = 0.0f;
static uint32_t auto_tune_current_peak_time = 0;
static bool auto_tune_has_detected_peak = false;

void PID_AutoTuneStart(float target_deviation) {
    auto_tune_active = true;
    auto_tune_target = target_deviation;
    auto_tune_start_time = to_ms_since_boot(get_absolute_time());
    
    // 清零峰值数组
    memset(auto_tune_peak_values, 0, sizeof(auto_tune_peak_values));
    memset(auto_tune_peak_times, 0, sizeof(auto_tune_peak_times));
    auto_tune_peak_count = 0;
    
    auto_tune_output_high = false;
    auto_tune_ku = 0.0f;
    auto_tune_tu = 0.0f;
    
    // 重置峰值检测状态
    auto_tune_last_input = 0.0f;
    auto_tune_finding_positive_peak = true;
    auto_tune_current_peak = 0.0f;
    auto_tune_current_peak_time = 0;
    auto_tune_has_detected_peak = false;
    
    // 重置PID状态
    PID_Reset();
    
    printf("[PID_AUTOTUNE] Auto-tune started. Target: %.2f\n", target_deviation);
    printf("[PID_AUTOTUNE] Using relay feedback method with actual period measurement\n");
}

void PID_AutoTuneStep(float input) {
    if (!auto_tune_active) return;
    
    uint32_t current_time = to_ms_since_boot(get_absolute_time());
    
    // ========== 第一部分：继电控制输出 ==========
    // 计算误差
    float error = auto_tune_target - input;
    
    // 带有滞环的继电控制
    if (error > 0.5f) {
        auto_tune_output_high = true;
    } else if (error < -0.5f) {
        auto_tune_output_high = false;
    }
    
    // ========== 第二部分：峰值检测 ==========
    // 检测输入的变化趋势
    float derivative = input - auto_tune_last_input;
    
    // 初始化当前峰值
    if (auto_tune_peak_count == 0 && !auto_tune_has_detected_peak) {
        auto_tune_current_peak = input;
        auto_tune_current_peak_time = current_time;
        auto_tune_has_detected_peak = true;
    }
    
    // 检测正向峰值（局部最大值）
    if (auto_tune_finding_positive_peak) {
        if (derivative > 0.01f) {
            // 仍在上升，更新当前峰值
            auto_tune_current_peak = input;
            auto_tune_current_peak_time = current_time;
        } else if (derivative < -0.01f) {
            // 开始下降，检测到正向峰值
            if (auto_tune_has_detected_peak) {
                // 记录这个峰值
                auto_tune_peak_values[auto_tune_peak_count] = auto_tune_current_peak;
                auto_tune_peak_times[auto_tune_peak_count] = auto_tune_current_peak_time;
                auto_tune_peak_count++;
                
                printf("[PID_AUTOTUNE] Detected positive peak #%d: value=%.3f, time=%u ms\n",
                       auto_tune_peak_count, auto_tune_current_peak, auto_tune_current_peak_time);
                
                // 切换到查找负向峰值
                auto_tune_finding_positive_peak = false;
                auto_tune_current_peak = input;
                auto_tune_current_peak_time = current_time;
            }
        }
    } else {
        // 检测负向峰值（局部最小值）
        if (derivative < -0.01f) {
            // 仍在下降，更新当前峰值
            auto_tune_current_peak = input;
            auto_tune_current_peak_time = current_time;
        } else if (derivative > 0.01f) {
            // 开始上升，检测到负向峰值
            if (auto_tune_has_detected_peak) {
                // 记录这个峰值
                auto_tune_peak_values[auto_tune_peak_count] = auto_tune_current_peak;
                auto_tune_peak_times[auto_tune_peak_count] = auto_tune_current_peak;
                auto_tune_peak_count++;
                
                printf("[PID_AUTOTUNE] Detected negative peak #%d: value=%.3f, time=%u ms\n",
                       auto_tune_peak_count, auto_tune_current_peak, auto_tune_current_peak_time);
                
                // 切换到查找正向峰值
                auto_tune_finding_positive_peak = true;
                auto_tune_current_peak = input;
                auto_tune_current_peak_time = current_time;
            }
        }
    }
    
    // 更新上一次的输入值
    auto_tune_last_input = input;
    
    // ========== 第三部分：当收集到足够的峰值时，计算PID参数 ==========
    // 需要至少4个峰值（2个正向 + 2个负向）来计算一个完整周期
    if (auto_tune_peak_count >= 4) {
        // 计算平均振幅
        float total_amplitude = 0.0f;
        int amplitude_count = 0;
        
        for (int i = 0; i < auto_tune_peak_count - 1; i += 2) {
            if (i + 1 < auto_tune_peak_count) {
                float peak_diff = fabs(auto_tune_peak_values[i] - auto_tune_peak_values[i + 1]);
                total_amplitude += peak_diff;
                amplitude_count++;
            }
        }
        
        float avg_amplitude = 0.0f;
        if (amplitude_count > 0) {
            avg_amplitude = (total_amplitude / amplitude_count) / 2.0f;
        }
        
        // 计算实际振荡周期 Tu
        // 使用相邻同类型峰值之间的时间差
        float total_period = 0.0f;
        int period_count = 0;
        
        for (int i = 2; i < auto_tune_peak_count; i += 2) {
            if (i < auto_tune_peak_count) {
                // 计算两个正向峰值之间的时间差
                uint32_t time_diff = auto_tune_peak_times[i] - auto_tune_peak_times[i - 2];
                float period_s = (float)time_diff / 1000.0f;
                total_period += period_s;
                period_count++;
                
                printf("[PID_AUTOTUNE] Period #%d: %.3f seconds\n", period_count, period_s);
            }
        }
        
        // 计算平均周期
        float avg_period = 0.0f;
        if (period_count > 0) {
            avg_period = total_period / period_count;
        }
        
        printf("[PID_AUTOTUNE] Analysis complete:\n");
        printf("[PID_AUTOTUNE]   Average amplitude: %.3f cm\n", avg_amplitude);
        printf("[PID_AUTOTUNE]   Average period (Tu): %.3f seconds\n", avg_period);
        
        // 检查计算结果是否有效
        if (avg_amplitude > 0.01f && avg_period > 0.01f) {
            // 计算最终增益 Ku (Ziegler-Nichols方法)
            // Ku = 4 * d_step / (pi * amplitude)
            auto_tune_ku = (4.0f * auto_tune_d_step) / (3.1415926535f * avg_amplitude);
            auto_tune_tu = avg_period;
            
            // 计算Ziegler-Nichols PID参数
            // Kp = 0.6 * Ku
            // Ki = 2 * Kp / Tu
            // Kd = Kp * Tu / 8
            auto_tune_kp = 0.6f * auto_tune_ku;
            auto_tune_ki = 2.0f * auto_tune_kp / auto_tune_tu;
            auto_tune_kd = auto_tune_kp * auto_tune_tu / 8.0f;
            
            printf("[PID_AUTOTUNE] PID parameters calculated:\n");
            printf("[PID_AUTOTUNE]   Ku (Ultimate Gain): %.3f\n", auto_tune_ku);
            printf("[PID_AUTOTUNE]   Tu (Ultimate Period): %.3f s\n", auto_tune_tu);
            printf("[PID_AUTOTUNE]   Recommended Kp: %.3f\n", auto_tune_kp);
            printf("[PID_AUTOTUNE]   Recommended Ki: %.3f\n", auto_tune_ki);
            printf("[PID_AUTOTUNE]   Recommended Kd: %.3f\n", auto_tune_kd);
            
            // 自动应用这些参数
            PID_SetTunings(auto_tune_kp, auto_tune_ki, auto_tune_kd);
            printf("[PID_AUTOTUNE] Parameters auto-applied to PID controller\n");
        } else {
            printf("[PID_AUTOTUNE] Error: Invalid amplitude or period\n");
            printf("[PID_AUTOTUNE] Using fallback parameters\n");
            auto_tune_kp = PID_KP_DEFAULT;
            auto_tune_ki = PID_KI_DEFAULT;
            auto_tune_kd = PID_KD_DEFAULT;
        }
        
        auto_tune_active = false;
        
        printf("[PID_AUTOTUNE] ========================================\n");
        printf("[PID_AUTOTUNE] Auto-tune complete!\n");
        printf("[PID_AUTOTUNE] Use PID_AutoTuneGetResults() to get parameters\n");
        printf("[PID_AUTOTUNE] Or use PID_SetTunings() to apply them\n");
        printf("[PID_AUTOTUNE] ========================================\n");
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
