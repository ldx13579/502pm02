#include "seeder_logic.h"
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "stepper.h"

// 圆周率常量
#ifndef PI
#define PI 3.14159265358979323846
#endif

// 地球半径 (米)
#define EARTH_RADIUS 6371000.0

// 静态变量
static Seeder_State_t seeder_state = SEEDER_STATE_IDLE;
static Seeder_Calculation_t seeder_calc;
static Seed_Record_Buffer_t seed_records;

// 回调函数指针
static SeederStateCallback state_callback = NULL;
static SeedEventCallback seed_event_callback = NULL;

// 前一次GPS数据
static GPS_Data_t last_gps_data;
static bool first_gps_fix = true;

void Seeder_Init(void) {
    // 初始化计算参数
    memset(&seeder_calc, 0, sizeof(Seeder_Calculation_t));
    seeder_calc.distance_to_next_seed = seeder_config.plant_spacing;
    seeder_calc.consecutive_misses = 0;
    seeder_calc.need_replant = false;
    
    // 初始化记录缓冲区
    memset(&seed_records, 0, sizeof(Seed_Record_Buffer_t));
    
    // 初始化GPS数据
    memset(&last_gps_data, 0, sizeof(GPS_Data_t));
    last_gps_data.valid = false;
    first_gps_fix = true;
    
    // 设置初始状态
    seeder_state = SEEDER_STATE_IDLE;
}

void Seeder_Update(void) {
    GPS_Data_t current_gps;
    
    // 更新GPS数据
    GPS_Update();
    
    // 获取最新GPS数据
    if (!GPS_GetData(&current_gps)) {
        return;
    }
    
    // 如果是第一次获取GPS定位
    if (first_gps_fix && current_gps.valid) {
        first_gps_fix = false;
        last_gps_data = current_gps;
        seeder_calc.last_latitude = current_gps.latitude;
        seeder_calc.last_longitude = current_gps.longitude;
        
        // 记录起始位置
        seeder_status.start_lat = current_gps.latitude;
        seeder_status.start_lon = current_gps.longitude;
        
        if (seeder_state == SEEDER_STATE_IDLE) {
            seeder_state = SEEDER_STATE_READY;
            if (state_callback != NULL) {
                state_callback(seeder_state);
            }
        }
        return;
    }
    
    // 只有在播种状态下才进行计算
    if (seeder_state != SEEDER_STATE_SEEDING && seeder_state != SEEDER_STATE_REPLANTING) {
        last_gps_data = current_gps;
        return;
    }
    
    // 计算与上一次位置的距离
    float distance = Seeder_CalculateDistance(
        last_gps_data.latitude, last_gps_data.longitude,
        current_gps.latitude, current_gps.longitude
    );
    
    // 更新累计行进距离 (转换为厘米)
    seeder_calc.distance_traveled += distance * 100.0f;
    
    // 更新当前速度
    seeder_status.current_speed = current_gps.speed;
    
    // 检查是否需要补种
    if (seeder_calc.need_replant) {
        // 计算到补种位置的距离
        float distance_to_replant = Seeder_CalculateDistance(
            current_gps.latitude, current_gps.longitude,
            seeder_calc.replant_lat, seeder_calc.replant_lon
        );
        
        // 当接近补种位置时触发补种 (1米范围内)
        if (distance_to_replant < 1.0f) {
            Seeder_TriggerReplant();
            seeder_calc.need_replant = false;
        }
    }
    
    // 计算到下一次播种的剩余距离
    seeder_calc.distance_to_next_seed -= distance * 100.0f;
    
    // 检查是否达到播种位置
    if (seeder_calc.distance_to_next_seed <= 0.0f) {
        // 触发播种
        Seeder_TriggerPlanting();
        
        // 重置距离计数器
        seeder_calc.distance_to_next_seed = seeder_config.plant_spacing;
        
        // 更新上一次播种位置
        seeder_calc.last_latitude = current_gps.latitude;
        seeder_calc.last_longitude = current_gps.longitude;
    }
    
    // 保存当前GPS数据
    last_gps_data = current_gps;
}

void Seeder_Start(void) {
    if (seeder_state == SEEDER_STATE_READY) {
        seeder_state = SEEDER_STATE_SEEDING;
        seeder_calc.distance_traveled = 0.0f;
        seeder_calc.distance_to_next_seed = seeder_config.plant_spacing;
        seeder_calc.consecutive_misses = 0;
        seeder_calc.need_replant = false;
        
        if (state_callback != NULL) {
            state_callback(seeder_state);
        }
    }
}

void Seeder_Stop(void) {
    if (seeder_state == SEEDER_STATE_SEEDING || seeder_state == SEEDER_STATE_REPLANTING) {
        seeder_state = SEEDER_STATE_IDLE;
        first_gps_fix = true;
        
        if (state_callback != NULL) {
            state_callback(seeder_state);
        }
    }
}

void Seeder_Pause(void) {
    if (seeder_state == SEEDER_STATE_SEEDING) {
        seeder_state = SEEDER_STATE_PAUSED;
        
        if (state_callback != NULL) {
            state_callback(seeder_state);
        }
    }
}

void Seeder_Resume(void) {
    if (seeder_state == SEEDER_STATE_PAUSED) {
        seeder_state = SEEDER_STATE_SEEDING;
        
        if (state_callback != NULL) {
            state_callback(seeder_state);
        }
    }
}

Seeder_State_t Seeder_GetState(void) {
    return seeder_state;
}

uint32_t Seeder_GetTotalSeeds(void) {
    return seeder_status.total_seeds;
}

uint32_t Seeder_GetMissedSeeds(void) {
    return seeder_status.missed_seeds;
}

uint32_t Seeder_GetReplantedSeeds(void) {
    return seeder_status.replanted_seeds;
}

// 使用Haversine公式计算两点之间的距离 (单位: 米)
float Seeder_CalculateDistance(double lat1, double lon1, double lat2, double lon2) {
    // 转换为弧度
    double lat1_rad = lat1 * PI / 180.0;
    double lon1_rad = lon1 * PI / 180.0;
    double lat2_rad = lat2 * PI / 180.0;
    double lon2_rad = lon2 * PI / 180.0;
    
    // 计算差值
    double dlat = lat2_rad - lat1_rad;
    double dlon = lon2_rad - lon1_rad;
    
    // Haversine公式
    double a = pow(sin(dlat / 2.0), 2) + 
               cos(lat1_rad) * cos(lat2_rad) * 
               pow(sin(dlon / 2.0), 2);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    
    // 返回距离 (米)
    return (float)(EARTH_RADIUS * c);
}

uint32_t Seeder_CalculateStepsForPlanting(float plant_spacing_cm) {
    // 计算播种盘旋转一个齿位所需的步数
    // 播种盘有 SEEDER_DISK_TEETH 个齿，每转一圈播种一次
    
    float angle_per_seed = 360.0f / SEEDER_DISK_TEETH;
    float revolutions_per_seed = angle_per_seed / 360.0f;
    
    // 计算总步数
    uint32_t steps = (uint32_t)(revolutions_per_seed * 
                                  main_motor.steps_per_rev * 
                                  main_motor.microsteps);
    
    return steps;
}

float Seeder_CalculateMotorDelay(float speed_kmh) {
    if (speed_kmh <= 0.0f) {
        return 1000.0f;  // 默认延迟
    }
    
    // 转换速度单位: km/h -> cm/s
    float speed_cm_per_s = speed_kmh * 100000.0f / 3600.0f;
    
    // 假设播种盘直径 (示例值，实际需根据硬件调整)
    float seeder_diameter_cm = 10.0f;
    
    // 计算延迟
    return Stepper_CalculateDelayUs(speed_cm_per_s, seeder_diameter_cm,
                                     main_motor.steps_per_rev, main_motor.microsteps);
}

void Seeder_TriggerPlanting(void) {
    GPS_Data_t current_gps;
    
    // 获取当前位置
    if (GPS_GetData(&current_gps) && current_gps.valid) {
        // 记录播种事件
        Seeder_AddRecord(current_gps.latitude, current_gps.longitude, true, false);
        
        // 触发播种事件回调
        if (seed_event_callback != NULL) {
            seed_event_callback(SEED_EVENT_PLANT, current_gps.latitude, current_gps.longitude);
        }
    }
    
    // 计算需要的步数
    uint32_t steps = Seeder_CalculateStepsForPlanting(seeder_config.plant_spacing);
    
    // 计算电机延迟 (基于当前速度)
    float delay_us = Seeder_CalculateMotorDelay(seeder_status.current_speed);
    
    // 驱动步进电机
    Stepper_Steps(&main_motor, steps, (uint32_t)delay_us);
    
    // 更新统计
    seeder_status.total_seeds++;
    
    // 重置连续漏播计数器 (等待种子检测)
    seeder_calc.consecutive_misses = 0;
}

void Seeder_TriggerReplant(void) {
    // 计算补种需要的步数
    uint32_t steps = Seeder_CalculateStepsForPlanting(seeder_config.plant_spacing);
    
    // 使用辅助电机进行补种
    Stepper_Steps(&aux_motor, steps, 1000);  // 固定延迟
    
    // 更新统计
    seeder_status.replanted_seeds++;
    
    // 记录补种事件
    GPS_Data_t current_gps;
    if (GPS_GetData(&current_gps) && current_gps.valid) {
        Seeder_AddRecord(current_gps.latitude, current_gps.longitude, true, true);
        
        if (seed_event_callback != NULL) {
            seed_event_callback(SEED_EVENT_REPLANT, current_gps.latitude, current_gps.longitude);
        }
    }
}

void Seeder_HandleSeedDetection(bool detected) {
    if (seeder_state != SEEDER_STATE_SEEDING) {
        return;
    }
    
    if (detected) {
        // 种子正常下落
        seeder_calc.consecutive_misses = 0;
    } else {
        // 漏播检测
        seeder_calc.consecutive_misses++;
        seeder_status.missed_seeds++;
        
        // 记录漏播位置
        GPS_Data_t current_gps;
        if (GPS_GetData(&current_gps) && current_gps.valid) {
            Seeder_AddRecord(current_gps.latitude, current_gps.longitude, false, false);
            
            if (seed_event_callback != NULL) {
                seed_event_callback(SEED_EVENT_MISS, current_gps.latitude, current_gps.longitude);
            }
            
            // 如果连续漏播达到阈值，设置补种位置
            if (seeder_calc.consecutive_misses >= MAX_MISS_SEEDS) {
                seeder_calc.need_replant = true;
                seeder_calc.replant_lat = current_gps.latitude;
                seeder_calc.replant_lon = current_gps.longitude;
            }
        }
    }
}

bool Seeder_AddRecord(double lat, double lon, bool planted, bool is_replant) {
    if (seed_records.count >= MAX_SEED_RECORDS) {
        // 缓冲区已满，使用循环覆盖
        seed_records.write_index = seed_records.write_index % MAX_SEED_RECORDS;
    }
    
    Seed_Record_t *record = &seed_records.records[seed_records.write_index];
    record->latitude = lat;
    record->longitude = lon;
    record->seed_planted = planted;
    record->is_replant = is_replant;
    record->timestamp = to_ms_since_boot(get_absolute_time());
    
    seed_records.write_index++;
    if (seed_records.count < MAX_SEED_RECORDS) {
        seed_records.count++;
    }
    
    return true;
}

void Seeder_ClearRecords(void) {
    memset(&seed_records, 0, sizeof(Seed_Record_Buffer_t));
}

uint16_t Seeder_GetRecordCount(void) {
    return seed_records.count;
}

Seed_Record_t* Seeder_GetRecord(uint16_t index) {
    if (index >= seed_records.count) {
        return NULL;
    }
    return &seed_records.records[index];
}

void Seeder_SetStateCallback(SeederStateCallback callback) {
    state_callback = callback;
}

void Seeder_SetSeedEventCallback(SeedEventCallback callback) {
    seed_event_callback = callback;
}
