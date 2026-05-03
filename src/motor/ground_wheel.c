#include "ground_wheel.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"

// 圆周率
#ifndef PI
#define PI 3.14159265358979323846
#endif

// 静态变量
static Ground_Wheel_State_t wheel_state = GROUND_WHEEL_STATE_IDLE;
static volatile int32_t pulse_count = 0;
static int32_t last_pulse_count = 0;
static float filter_alpha = SPEED_FILTER_ALPHA;
static float calibration_factor = 1.0f;
static bool calibrating = false;
static float calibration_distance_m = 0.0f;

// 速度计算相关
static absolute_time_t last_speed_update_time;
static float current_speed_cms = 0.0f;
static float filtered_speed_cms = 0.0f;
static bool direction = true;  // true = 向前

// 状态管理
void Ground_Wheel_Init(void) {
    wheel_state = GROUND_WHEEL_STATE_INITIALIZING;
    
    // 初始化GPIO引脚
    gpio_init(GROUND_WHEEL_ENCODER_A_PIN);
    gpio_init(GROUND_WHEEL_ENCODER_B_PIN);
    
    gpio_set_dir(GROUND_WHEEL_ENCODER_A_PIN, GPIO_IN);
    gpio_set_dir(GROUND_WHEEL_ENCODER_B_PIN, GPIO_IN);
    
    // 启用上拉电阻
    gpio_pull_up(GROUND_WHEEL_ENCODER_A_PIN);
    gpio_pull_up(GROUND_WHEEL_ENCODER_B_PIN);
    
    // 读取初始状态
    int32_t initial_a = gpio_get(GROUND_WHEEL_ENCODER_A_PIN);
    int32_t initial_b = gpio_get(GROUND_WHEEL_ENCODER_B_PIN);
    
    // 配置GPIO中断 (A相)
    gpio_set_irq_enabled_with_callback(GROUND_WHEEL_ENCODER_A_PIN,
                                        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                        true,
                                        &Ground_Wheel_GPIO_IRQHandler);
    
    // 重置计数器
    pulse_count = 0;
    last_pulse_count = 0;
    calibration_factor = 1.0f;
    calibrating = false;
    direction = true;
    
    // 初始化速度计算
    last_speed_update_time = get_absolute_time();
    current_speed_cms = 0.0f;
    filtered_speed_cms = 0.0f;
    
    // 更新全局数据结构
    ground_wheel_data.pulse_count = 0;
    ground_wheel_data.last_pulse_count = 0;
    ground_wheel_data.distance_cm = 0.0f;
    ground_wheel_data.speed_cm_s = 0.0f;
    ground_wheel_data.speed_kmh = 0.0f;
    ground_wheel_data.filtered_speed_cm_s = 0.0f;
    ground_wheel_data.filtered_speed_kmh = 0.0f;
    ground_wheel_data.last_update_time = to_ms_since_boot(get_absolute_time());
    ground_wheel_data.direction = true;
    ground_wheel_data.valid = true;
    
    wheel_state = GROUND_WHEEL_STATE_RUNNING;
}

void Ground_Wheel_Update(void) {
    if (wheel_state != GROUND_WHEEL_STATE_RUNNING) {
        return;
    }
    
    // 计算速度
    absolute_time_t now = get_absolute_time();
    int64_t time_diff_us = absolute_time_diff_us(last_speed_update_time, now);
    
    // 每50ms更新一次速度
    if (time_diff_us >= 50000) {
        int32_t delta_pulses = pulse_count - last_pulse_count;
        
        if (delta_pulses != 0) {
            // 计算原始速度
            float delta_distance = Ground_Wheel_CalculateDistanceFromPulses(delta_pulses);
            float time_diff_s = (float)time_diff_us / 1000000.0f;
            
            if (time_diff_s > 0.001f) {
                current_speed_cms = delta_distance / time_diff_s;
                
                // 应用低通滤波
                // filtered = alpha * current + (1 - alpha) * last_filtered
                filtered_speed_cms = filter_alpha * current_speed_cms + 
                                    (1.0f - filter_alpha) * filtered_speed_cms;
            }
        } else {
            // 没有脉冲，速度逐渐衰减到0
            filtered_speed_cms = 0.95f * filtered_speed_cms;
            if (fabs(filtered_speed_cms) < 0.01f) {
                filtered_speed_cms = 0.0f;
            }
            current_speed_cms = 0.0f;
        }
        
        last_pulse_count = pulse_count;
        last_speed_update_time = now;
        
        // 更新全局数据结构
        ground_wheel_data.pulse_count = pulse_count;
        ground_wheel_data.last_pulse_count = last_pulse_count;
        ground_wheel_data.distance_cm = Ground_Wheel_GetDistanceCM();
        ground_wheel_data.speed_cm_s = current_speed_cms;
        ground_wheel_data.speed_kmh = current_speed_cms * 0.036f;
        ground_wheel_data.filtered_speed_cm_s = filtered_speed_cms;
        ground_wheel_data.filtered_speed_kmh = filtered_speed_cms * 0.036f;
        ground_wheel_data.last_update_time = to_ms_since_boot(now);
        ground_wheel_data.direction = direction;
    }
}

Ground_Wheel_State_t Ground_Wheel_GetState(void) {
    return wheel_state;
}

// 中断处理函数
void Ground_Wheel_GPIO_IRQHandler(void) {
    // 读取当前引脚状态
    int32_t a_state = gpio_get(GROUND_WHEEL_ENCODER_A_PIN);
    int32_t b_state = gpio_get(GROUND_WHEEL_ENCODER_B_PIN);
    
    // 检查是哪个引脚触发了中断
    uint32_t events = gpio_get_irq_event_mask(GROUND_WHEEL_ENCODER_A_PIN);
    
    if (events & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(GROUND_WHEEL_ENCODER_A_PIN, GPIO_IRQ_EDGE_RISE);
        
        // A相上升沿时，根据B相状态判断方向
        if (b_state == 0) {
            // 正向
            direction = true;
            pulse_count++;
        } else {
            // 反向
            direction = false;
            pulse_count--;
        }
    }
    
    if (events & GPIO_IRQ_EDGE_FALL) {
        gpio_acknowledge_irq(GROUND_WHEEL_ENCODER_A_PIN, GPIO_IRQ_EDGE_FALL);
        
        // A相下降沿时，根据B相状态判断方向
        if (b_state == 1) {
            direction = true;
            pulse_count++;
        } else {
            direction = false;
            pulse_count--;
        }
    }
}

int32_t Ground_Wheel_GetPulseCount(void) {
    return pulse_count;
}

void Ground_Wheel_ResetPulseCount(void) {
    pulse_count = 0;
    last_pulse_count = 0;
    ground_wheel_data.distance_cm = 0.0f;
}

int32_t Ground_Wheel_GetDeltaPulses(void) {
    return pulse_count - last_pulse_count;
}

float Ground_Wheel_GetDistanceCM(void) {
    return Ground_Wheel_CalculateDistanceFromPulses(pulse_count) * calibration_factor;
}

float Ground_Wheel_GetDeltaDistanceCM(void) {
    int32_t delta = pulse_count - last_pulse_count;
    return Ground_Wheel_CalculateDistanceFromPulses(delta) * calibration_factor;
}

float Ground_Wheel_CalculateDistanceFromPulses(int32_t pulses) {
    // 计算轮子周长
    float circumference = PI * GROUND_WHEEL_DIAMETER_CM;
    
    // 每转脉冲数（4倍频）
    float pulses_per_rev = (float)GROUND_WHEEL_ENCODER_PPR * 4.0f;
    
    // 计算距离
    if (pulses_per_rev > 0.0f) {
        return (float)pulses / pulses_per_rev * circumference;
    }
    
    return 0.0f;
}

float Ground_Wheel_GetSpeedCMS(void) {
    return filtered_speed_cms * calibration_factor;
}

float Ground_Wheel_GetSpeedKMH(void) {
    // cm/s -> km/h: 乘以 0.036
    return filtered_speed_cms * 0.036f * calibration_factor;
}

float Ground_Wheel_GetRawSpeedCMS(void) {
    return current_speed_cms * calibration_factor;
}

void Ground_Wheel_SetFilterAlpha(float alpha) {
    // 限制alpha范围 (0.01 - 1.0)
    if (alpha >= 0.01f && alpha <= 1.0f) {
        filter_alpha = alpha;
    }
}

float Ground_Wheel_GetFilterAlpha(void) {
    return filter_alpha;
}

bool Ground_Wheel_GetDirection(void) {
    return direction;
}

bool Ground_Wheel_IsValid(void) {
    return ground_wheel_data.valid;
}

// 校准功能
void Ground_Wheel_StartCalibration(float known_distance_m) {
    calibrating = true;
    calibration_distance_m = known_distance_m;
    Ground_Wheel_ResetPulseCount();
}

void Ground_Wheel_StopCalibration(void) {
    if (!calibrating) {
        return;
    }
    
    calibrating = false;
    
    // 计算校准因子
    float measured_distance_cm = Ground_Wheel_CalculateDistanceFromPulses(pulse_count);
    float known_distance_cm = calibration_distance_m * 100.0f;
    
    if (measured_distance_cm > 1.0f) {
        calibration_factor = known_distance_cm / measured_distance_cm;
        
        // 限制校准因子范围 (0.5 ~ 2.0)
        if (calibration_factor < 0.5f) {
            calibration_factor = 0.5f;
        } else if (calibration_factor > 2.0f) {
            calibration_factor = 2.0f;
        }
    }
    
    printf("[GROUND_WHEEL] Calibration complete. Factor: %.3f\n", calibration_factor);
}

float Ground_Wheel_GetCalibrationFactor(void) {
    return calibration_factor;
}
