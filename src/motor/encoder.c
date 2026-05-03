#include "encoder.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"

// 圆周率
#ifndef PI
#define PI 3.14159265358979323846
#endif

// 静态变量
static Encoder_State_t encoder_state = ENCODER_STATE_IDLE;
static volatile int32_t pulse_count = 0;
static int32_t last_pulse_count = 0;
static float calibration_factor = 1.0f;
static bool calibrating = false;

// GPS校准相关
static float gps_reference_distance = 0.0f;
static float last_encoder_distance = 0.0f;
static float gps_encoder_deviation = 0.0f;

// 速度计算相关
static absolute_time_t last_speed_update_time;
static float current_speed_cms = 0.0f;

// 方向检测
static Encoder_Direction_t current_direction = ENCODER_DIR_FORWARD;
static int32_t last_a_state = 0;
static int32_t last_b_state = 0;

void Encoder_GPIO_IRQHandler(void) {
    // 读取当前引脚状态
    int32_t a_state = gpio_get(ENCODER_A_PIN);
    int32_t b_state = gpio_get(ENCODER_B_PIN);
    
    // 检查是哪个引脚触发了中断
    uint32_t events = gpio_get_irq_event_mask(ENCODER_A_PIN);
    
    if (events & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(ENCODER_A_PIN, GPIO_IRQ_EDGE_RISE);
        
        // A相上升沿时，根据B相状态判断方向
        if (b_state == 0) {
            // 正向
            current_direction = ENCODER_DIR_FORWARD;
            pulse_count++;
        } else {
            // 反向
            current_direction = ENCODER_DIR_BACKWARD;
            pulse_count--;
        }
    }
    
    if (events & GPIO_IRQ_EDGE_FALL) {
        gpio_acknowledge_irq(ENCODER_A_PIN, GPIO_IRQ_EDGE_FALL);
        
        // A相下降沿时，根据B相状态判断方向
        if (b_state == 1) {
            current_direction = ENCODER_DIR_FORWARD;
            pulse_count++;
        } else {
            current_direction = ENCODER_DIR_BACKWARD;
            pulse_count--;
        }
    }
    
    // 更新状态
    last_a_state = a_state;
    last_b_state = b_state;
}

void Encoder_Init(void) {
    encoder_state = ENCODER_STATE_INITIALIZING;
    
    // 初始化GPIO引脚
    gpio_init(ENCODER_A_PIN);
    gpio_init(ENCODER_B_PIN);
    
    gpio_set_dir(ENCODER_A_PIN, GPIO_IN);
    gpio_set_dir(ENCODER_B_PIN, GPIO_IN);
    
    // 启用上拉电阻
    gpio_pull_up(ENCODER_A_PIN);
    gpio_pull_up(ENCODER_B_PIN);
    
    // 读取初始状态
    last_a_state = gpio_get(ENCODER_A_PIN);
    last_b_state = gpio_get(ENCODER_B_PIN);
    
    // 配置GPIO中断
    gpio_set_irq_enabled_with_callback(ENCODER_A_PIN, 
                                        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                        true,
                                        &Encoder_GPIO_IRQHandler);
    
    // 重置计数器
    pulse_count = 0;
    last_pulse_count = 0;
    calibration_factor = 1.0f;
    calibrating = false;
    
    // 初始化速度计算
    last_speed_update_time = get_absolute_time();
    current_speed_cms = 0.0f;
    
    // 初始化GPS校准
    gps_reference_distance = 0.0f;
    last_encoder_distance = 0.0f;
    gps_encoder_deviation = 0.0f;
    
    encoder_state = ENCODER_STATE_RUNNING;
}

void Encoder_Update(void) {
    if (encoder_state != ENCODER_STATE_RUNNING) {
        return;
    }
    
    // 计算速度
    absolute_time_t now = get_absolute_time();
    int64_t time_diff_us = absolute_time_diff_us(last_speed_update_time, now);
    
    if (time_diff_us >= 100000) {  // 每100ms更新一次速度
        int32_t delta_pulses = pulse_count - last_pulse_count;
        float delta_distance = Encoder_CalculateDistanceFromPulses(delta_pulses);
        float time_diff_s = (float)time_diff_us / 1000000.0f;
        
        if (time_diff_s > 0.001f) {
            current_speed_cms = delta_distance / time_diff_s;
        }
        
        last_pulse_count = pulse_count;
        last_speed_update_time = now;
    }
    
    // 更新编码器数据结构
    encoder_data.pulse_count = pulse_count;
    encoder_data.last_pulse_count = last_pulse_count;
    encoder_data.distance_cm = Encoder_GetDistanceCM();
    encoder_data.speed_cm_s = current_speed_cms;
    encoder_data.last_update_time = to_ms_since_boot(get_absolute_time());
    encoder_data.direction = (current_direction == ENCODER_DIR_FORWARD);
}

Encoder_State_t Encoder_GetState(void) {
    return encoder_state;
}

int32_t Encoder_GetPulseCount(void) {
    return pulse_count;
}

void Encoder_ResetPulseCount(void) {
    pulse_count = 0;
    last_pulse_count = 0;
    last_encoder_distance = 0.0f;
}

int32_t Encoder_GetDeltaPulses(void) {
    return pulse_count - last_pulse_count;
}

float Encoder_GetDistanceCM(void) {
    return Encoder_CalculateDistanceFromPulses(pulse_count) * calibration_factor;
}

float Encoder_GetDeltaDistanceCM(void) {
    int32_t delta = pulse_count - last_pulse_count;
    return Encoder_CalculateDistanceFromPulses(delta) * calibration_factor;
}

float Encoder_CalculateDistanceFromPulses(int32_t pulses) {
    // 计算轮子周长
    float circumference = PI * WHEEL_DIAMETER_CM;
    
    // 每转脉冲数（4倍频）
    float pulses_per_rev = (float)ENCODER_PPR * 4.0f;
    
    // 计算距离
    if (pulses_per_rev > 0.0f) {
        return (float)pulses / pulses_per_rev * circumference;
    }
    
    return 0.0f;
}

float Encoder_GetSpeedCMS(void) {
    return current_speed_cms * calibration_factor;
}

float Encoder_GetSpeedKMH(void) {
    // cm/s -> km/h: 乘以 0.036
    return current_speed_cms * 0.036f * calibration_factor;
}

Encoder_Direction_t Encoder_GetDirection(void) {
    return current_direction;
}

void Encoder_StartCalibration(void) {
    calibrating = true;
    Encoder_ResetPulseCount();
    gps_reference_distance = 0.0f;
}

void Encoder_StopCalibration(void) {
    calibrating = false;
    
    // 计算校准因子
    if (gps_reference_distance > 0.0f && pulse_count != 0) {
        float encoder_distance = Encoder_CalculateDistanceFromPulses(pulse_count);
        if (encoder_distance > 0.001f) {
            // 转换GPS距离为厘米
            float gps_distance_cm = gps_reference_distance * 100.0f;
            calibration_factor = gps_distance_cm / encoder_distance;
            
            // 限制校准因子范围 (0.5 ~ 2.0)
            if (calibration_factor < 0.5f) {
                calibration_factor = 0.5f;
            } else if (calibration_factor > 2.0f) {
                calibration_factor = 2.0f;
            }
        }
    }
}

bool Encoder_IsCalibrating(void) {
    return calibrating;
}

float Encoder_GetCalibrationFactor(void) {
    return calibration_factor;
}

void Encoder_SetCalibrationFactor(float factor) {
    if (factor >= 0.5f && factor <= 2.0f) {
        calibration_factor = factor;
    }
}

float Encoder_GetGPSEncoderDeviation(void) {
    return gps_encoder_deviation;
}

void Encoder_UpdateGPSReference(float gps_distance_m) {
    if (calibrating) {
        gps_reference_distance = gps_distance_m;
    } else {
        // 计算偏差用于实时校正
        float current_encoder_distance = Encoder_GetDistanceCM() / 100.0f;  // 转换为米
        
        if (last_encoder_distance > 0.0f) {
            float encoder_delta = current_encoder_distance - last_encoder_distance;
            float gps_delta = gps_distance_m - gps_reference_distance;
            
            if (fabs(encoder_delta) > 0.01f) {
                // 计算偏差百分比
                gps_encoder_deviation = (gps_delta - encoder_delta) / encoder_delta * 100.0f;
            }
        }
        
        last_encoder_distance = current_encoder_distance;
        gps_reference_distance = gps_distance_m;
    }
}
