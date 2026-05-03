#include "infrared.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"

// 全局传感器实例
IR_Sensor_t ir_sensor_left;
IR_Sensor_t ir_sensor_right;

// 检测超时相关
static uint32_t detection_timeout = 0;
static absolute_time_t detection_start_time;
static bool detection_timer_active = false;

// 回调函数
static IR_DetectionCallback detection_callback = NULL;

void IR_Init(void) {
    // 初始化左侧传感器
    ir_sensor_left.pin = IR_SENSOR_LEFT_PIN;
    ir_sensor_left.state = IR_SENSOR_IDLE;
    ir_sensor_left.last_value = false;
    ir_sensor_left.detection_time = 0;
    ir_sensor_left.detection_count = 0;
    ir_sensor_left.miss_count = 0;
    
    // 初始化右侧传感器
    ir_sensor_right.pin = IR_SENSOR_RIGHT_PIN;
    ir_sensor_right.state = IR_SENSOR_IDLE;
    ir_sensor_right.last_value = false;
    ir_sensor_right.detection_time = 0;
    ir_sensor_right.detection_count = 0;
    ir_sensor_right.miss_count = 0;
    
    // 初始化GPIO引脚为输入模式
    gpio_init(IR_SENSOR_LEFT_PIN);
    gpio_set_dir(IR_SENSOR_LEFT_PIN, GPIO_IN);
    gpio_pull_up(IR_SENSOR_LEFT_PIN);  // 启用上拉电阻
    
    gpio_init(IR_SENSOR_RIGHT_PIN);
    gpio_set_dir(IR_SENSOR_RIGHT_PIN, GPIO_IN);
    gpio_pull_up(IR_SENSOR_RIGHT_PIN);  // 启用上拉电阻
    
    // 重置检测定时器
    detection_timer_active = false;
    detection_timeout = 0;
}

void IR_Update(void) {
    // 读取左侧传感器
    bool left_value = !gpio_get(IR_SENSOR_LEFT_PIN);  // 低电平有效
    // 读取右侧传感器
    bool right_value = !gpio_get(IR_SENSOR_RIGHT_PIN);  // 低电平有效
    
    // 处理左侧传感器
    if (left_value != ir_sensor_left.last_value) {
        if (left_value) {
            // 检测到种子（上升沿）
            ir_sensor_left.state = IR_SENSOR_DETECTED;
            ir_sensor_left.detection_time = to_ms_since_boot(get_absolute_time());
            ir_sensor_left.detection_count++;
            
            if (detection_callback != NULL) {
                detection_callback(IR_SENSOR_LEFT, true);
            }
        }
        ir_sensor_left.last_value = left_value;
    }
    
    // 处理右侧传感器
    if (right_value != ir_sensor_right.last_value) {
        if (right_value) {
            // 检测到种子（上升沿）
            ir_sensor_right.state = IR_SENSOR_DETECTED;
            ir_sensor_right.detection_time = to_ms_since_boot(get_absolute_time());
            ir_sensor_right.detection_count++;
            
            if (detection_callback != NULL) {
                detection_callback(IR_SENSOR_RIGHT, true);
            }
        }
        ir_sensor_right.last_value = right_value;
    }
    
    // 检查超时
    if (detection_timer_active) {
        if (absolute_time_diff_us(detection_start_time, get_absolute_time()) >= detection_timeout * 1000) {
            // 超时，检查是否有传感器未检测到
            if (ir_sensor_left.state != IR_SENSOR_DETECTED) {
                ir_sensor_left.state = IR_SENSOR_MISSED;
                ir_sensor_left.miss_count++;
                
                if (detection_callback != NULL) {
                    detection_callback(IR_SENSOR_LEFT, false);
                }
            }
            if (ir_sensor_right.state != IR_SENSOR_DETECTED) {
                ir_sensor_right.state = IR_SENSOR_MISSED;
                ir_sensor_right.miss_count++;
                
                if (detection_callback != NULL) {
                    detection_callback(IR_SENSOR_RIGHT, false);
                }
            }
            
            detection_timer_active = false;
        }
    }
}

bool IR_DetectSeed(IR_SensorPosition_t sensor) {
    IR_Sensor_t *target_sensor;
    
    if (sensor == IR_SENSOR_LEFT) {
        target_sensor = &ir_sensor_left;
    } else {
        target_sensor = &ir_sensor_right;
    }
    
    // 直接读取当前状态
    bool detected = !gpio_get(target_sensor->pin);
    
    if (detected) {
        target_sensor->state = IR_SENSOR_DETECTED;
        target_sensor->detection_time = to_ms_since_boot(get_absolute_time());
    }
    
    return detected;
}

bool IR_CheckBothSensors(void) {
    // 检查两个传感器是否至少有一个检测到种子
    bool left_detected = IR_DetectSeed(IR_SENSOR_LEFT);
    bool right_detected = IR_DetectSeed(IR_SENSOR_RIGHT);
    
    return left_detected || right_detected;
}

void IR_ResetDetection(void) {
    // 重置左侧传感器
    ir_sensor_left.state = IR_SENSOR_IDLE;
    ir_sensor_left.last_value = false;
    
    // 重置右侧传感器
    ir_sensor_right.state = IR_SENSOR_IDLE;
    ir_sensor_right.last_value = false;
    
    // 重置定时器
    detection_timer_active = false;
}

void IR_StartDetectionTimer(uint32_t timeout_ms) {
    detection_timeout = timeout_ms;
    detection_start_time = get_absolute_time();
    detection_timer_active = true;
    
    // 重置传感器状态为等待
    ir_sensor_left.state = IR_SENSOR_WAITING;
    ir_sensor_right.state = IR_SENSOR_WAITING;
}

bool IR_IsDetectionTimeout(void) {
    if (!detection_timer_active) {
        return false;
    }
    
    return absolute_time_diff_us(detection_start_time, get_absolute_time()) >= detection_timeout * 1000;
}

IR_SensorState_t IR_GetState(IR_SensorPosition_t sensor) {
    if (sensor == IR_SENSOR_LEFT) {
        return ir_sensor_left.state;
    } else {
        return ir_sensor_right.state;
    }
}

uint32_t IR_GetDetectionCount(IR_SensorPosition_t sensor) {
    if (sensor == IR_SENSOR_LEFT) {
        return ir_sensor_left.detection_count;
    } else {
        return ir_sensor_right.detection_count;
    }
}

uint32_t IR_GetMissCount(IR_SensorPosition_t sensor) {
    if (sensor == IR_SENSOR_LEFT) {
        return ir_sensor_left.miss_count;
    } else {
        return ir_sensor_right.miss_count;
    }
}

void IR_SetDetectionCallback(IR_DetectionCallback callback) {
    detection_callback = callback;
}
