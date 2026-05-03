#include "seeder_logic.h"
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "stepper.h"
#include "encoder.h"
#include "ground_wheel.h"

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
static TurnCallback turn_callback = NULL;

// 前一次GPS数据
static GPS_Data_t last_gps_data;
static bool first_gps_fix = true;

// 当前行累计距离
static float current_row_gps_distance = 0.0f;
static double row_start_lat = 0.0;
static double row_start_lon = 0.0;

void Seeder_Init(void) {
    // 初始化计算参数
    memset(&seeder_calc, 0, sizeof(Seeder_Calculation_t));
    seeder_calc.distance_to_next_seed = seeder_config.plant_spacing;
    seeder_calc.replant_state = REPLANT_STATE_IDLE;
    seeder_calc.pending_replant = false;
    seeder_calc.retry_attempts = 0;
    seeder_calc.use_gps_distance = true;
    seeder_calc.encoder_distance_offset = 0.0f;
    seeder_calc.total_row_distance = 0.0f;
    
    // 初始化记录缓冲区
    memset(&seed_records, 0, sizeof(Seed_Record_Buffer_t));
    seed_records.sequence_number = 1;
    
    // 初始化GPS数据
    memset(&last_gps_data, 0, sizeof(GPS_Data_t));
    last_gps_data.valid = false;
    first_gps_fix = true;
    
    // 重置行距离
    current_row_gps_distance = 0.0f;
    row_start_lat = 0.0;
    row_start_lon = 0.0;
    
    // 初始化融合模块
    Seeder_Fusion_Init();
    
    // 设置初始状态
    seeder_state = SEEDER_STATE_IDLE;
}

void Seeder_Update(void) {
    GPS_Data_t current_gps;
    
    // 更新编码器
    Encoder_Update();
    
    // 更新GPS数据
    GPS_Update();
    
    // 获取最新GPS数据
    bool has_gps_data = GPS_GetData(&current_gps);
    
    // 距离融合更新
    if (has_gps_data && current_gps.valid) {
        // 计算GPS增量距离
        float gps_delta = 0.0f;
        if (last_gps_data.valid) {
            gps_delta = Seeder_CalculateDistance(
                last_gps_data.latitude, last_gps_data.longitude,
                current_gps.latitude, current_gps.longitude
            );
        }
        
        // 获取编码器增量距离
        float encoder_delta = Encoder_GetDeltaDistanceCM() / 100.0f;  // 转换为米
        
        // 更新融合
        Seeder_Fusion_Update(
            gps_delta, 
            encoder_delta, 
            current_gps.valid,
            current_gps.satellites
        );
        
        // 保存当前GPS数据
        last_gps_data = current_gps;
    } else {
        // 无有效GPS，仅使用编码器
        float encoder_delta = Encoder_GetDeltaDistanceCM() / 100.0f;
        Seeder_Fusion_Update(0.0f, encoder_delta, false, 0);
    }
    
    // 如果是第一次获取GPS定位
    if (first_gps_fix && has_gps_data && current_gps.valid) {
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
    if (seeder_state != SEEDER_STATE_SEEDING) {
        return;
    }
    
    // 获取融合后的距离增量
    float distance = Seeder_Fusion_GetDelta();
    
    // 更新累计行进距离
    seeder_calc.distance_traveled += distance;
    seeder_calc.total_row_distance += distance;
    
    // 更新当前速度
    seeder_status.current_speed = Seeder_GetCurrentSpeed();
    
    // 检查转向点
    Seeder_CheckTurnPoint();
    
    // 计算到下一次播种的剩余距离
    seeder_calc.distance_to_next_seed -= distance * 100.0f;  // 转换为厘米
    
    // 检查是否达到播种位置
    if (seeder_calc.distance_to_next_seed <= 0.0f) {
        // 触发播种
        Seeder_TriggerPlanting();
        
        // 重置距离计数器
        seeder_calc.distance_to_next_seed = seeder_config.plant_spacing;
        
        // 更新上一次播种位置
        if (has_gps_data && current_gps.valid) {
            seeder_calc.last_latitude = current_gps.latitude;
            seeder_calc.last_longitude = current_gps.longitude;
        }
    }
}

void Seeder_Start(void) {
    if (seeder_state == SEEDER_STATE_READY) {
        seeder_state = SEEDER_STATE_SEEDING;
        seeder_calc.distance_traveled = 0.0f;
        seeder_calc.distance_to_next_seed = seeder_config.plant_spacing;
        seeder_calc.total_row_distance = 0.0f;
        seeder_calc.replant_state = REPLANT_STATE_IDLE;
        seeder_calc.pending_replant = false;
        seeder_calc.retry_attempts = 0;
        
        // 重置融合距离
        Seeder_Fusion_Init();
        
        // 重置编码器
        Encoder_ResetPulseCount();
        seeder_calc.encoder_distance_offset = 0.0f;
        
        // 记录当前行起始位置
        if (last_gps_data.valid) {
            row_start_lat = last_gps_data.latitude;
            row_start_lon = last_gps_data.longitude;
            seeder_status.current_row_start_lat = row_start_lat;
            seeder_status.current_row_start_lon = row_start_lon;
        }
        current_row_gps_distance = 0.0f;
        
        // 开始新行
        Seeder_StartNewRow();
        
        if (state_callback != NULL) {
            state_callback(seeder_state);
        }
    }
}

void Seeder_Stop(void) {
    if (seeder_state == SEEDER_STATE_SEEDING || 
        seeder_state == SEEDER_STATE_REPLANTING ||
        seeder_state == SEEDER_STATE_TURNING) {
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

// 补种标志检查函数
bool Seeder_HasPendingReplant(void) {
    return seeder_calc.pending_replant;
}

void Seeder_ClearPendingReplant(void) {
    seeder_calc.pending_replant = false;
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

uint32_t Seeder_CalculateStepsForRetry(uint8_t teeth_count) {
    // 计算重试所需的步数（多转指定齿数）
    float angle_per_tooth = 360.0f / SEEDER_DISK_TEETH;
    float total_angle = angle_per_tooth * teeth_count;
    float revolutions = total_angle / 360.0f;
    
    uint32_t steps = (uint32_t)(revolutions * 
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

float Seeder_GetCurrentDistance(void) {
    return Seeder_Fusion_GetDistance();
}

float Seeder_GetCurrentSpeed(void) {
    // 优先使用地轮测速（最准确，不受颠簸影响）
    // 仅在地轮传感器有效时使用
    if (Ground_Wheel_IsValid()) {
        float ground_speed = Ground_Wheel_GetSpeedKMH();
        if (ground_speed > 0.1f) {
            return ground_speed;
        }
        // 即使速度为0，只要传感器有效也返回0（表示静止）
        return 0.0f;
    }
    
    // 地轮传感器无效时，回退至GPS速度
    GPS_Data_t current_gps;
    if (GPS_GetData(&current_gps) && current_gps.valid) {
        if (current_gps.speed > 0.1f) {
            return current_gps.speed;
        }
        return 0.0f;
    }
    
    // 都无效时返回0
    return 0.0f;
}

void Seeder_UpdateDistanceFusion(float gps_delta_m, float encoder_delta_m, uint8_t satellite_count) {
    // 这个函数已被Seeder_Fusion_Update替代
    // 保留接口以兼容旧代码
}

// ========== 距离融合实现 ==========

void Seeder_Fusion_Init(void) {
    fusion_data.state = FUSION_STATE_GPS_ONLY;
    fusion_data.fused_distance = 0.0f;
    fusion_data.last_gps_distance = 0.0f;
    fusion_data.last_encoder_distance = 0.0f;
    fusion_data.last_fused_distance = 0.0f;
    fusion_data.alpha = FUSION_ALPHA_DEFAULT;
    fusion_data.gps_weight = FUSION_GPS_WEIGHT_HIGH;
    fusion_data.encoder_offset = 0.0f;
    fusion_data.correction_offset = 0.0f;
    fusion_data.gps_was_good = true;
}

void Seeder_Fusion_Update(float gps_distance_m, float encoder_distance_m, bool gps_valid, uint8_t satellites) {
    // 保存上一次融合距离
    fusion_data.last_fused_distance = fusion_data.fused_distance;
    
    // 判断GPS信号质量
    bool gps_good = gps_valid && (satellites >= FUSION_MIN_SATELLITES);
    
    // 状态机管理
    if (gps_good) {
        if (!fusion_data.gps_was_good) {
            // GPS从差变好，进入校正模式
            fusion_data.state = FUSION_STATE_CORRECTING;
            
            // 计算需要校正的偏移量
            // GPS恢复时，逐渐将融合距离向GPS方向校正
            fusion_data.correction_offset = 0.0f;
            
            printf("[FUSION] GPS recovered, starting correction\n");
        } else {
            // GPS持续良好，使用融合模式
            fusion_data.state = FUSION_STATE_FUSED;
            fusion_data.gps_weight = FUSION_GPS_WEIGHT_HIGH;
        }
    } else {
        if (fusion_data.gps_was_good) {
            // GPS从好变差，切换到编码器为主
            fusion_data.state = FUSION_STATE_ENCODER_ONLY;
            fusion_data.encoder_offset = fusion_data.fused_distance;
            
            printf("[FUSION] GPS degraded, switching to encoder only\n");
        } else {
            // GPS持续较差，保持编码器模式
            fusion_data.state = FUSION_STATE_ENCODER_ONLY;
        }
    }
    
    // 更新GPS良好状态标记
    fusion_data.gps_was_good = gps_good;
    
    // 根据状态执行不同的融合策略
    float delta_distance = 0.0f;
    
    switch (fusion_data.state) {
        case FUSION_STATE_FUSED:
            // 指数滑动平均融合
            // fused = alpha * gps + (1 - alpha) * encoder
            // 这里使用增量距离进行融合
            if (gps_valid) {
                // 动态调整权重
                if (satellites >= 6) {
                    fusion_data.gps_weight = FUSION_GPS_WEIGHT_HIGH;
                } else if (satellites >= 4) {
                    fusion_data.gps_weight = 0.5f;
                } else {
                    fusion_data.gps_weight = FUSION_GPS_WEIGHT_LOW;
                }
                
                // 计算融合增量
                delta_distance = fusion_data.gps_weight * gps_distance_m + 
                                (1.0f - fusion_data.gps_weight) * encoder_distance_m;
            } else {
                delta_distance = encoder_distance_m;
            }
            break;
            
        case FUSION_STATE_CORRECTING:
            // GPS恢复后，逐步校正
            // 使用较低的校正速率，避免阶跃
            delta_distance = encoder_distance_m;
            
            // 计算GPS与当前融合的偏差
            // 这里简化处理：在后续的更新中逐渐调整
            
            // 如果偏差较大，逐步校正
            if (fusion_data.correction_offset < 1.0f) {
                fusion_data.correction_offset += FUSION_CORRECTION_RATE;
                if (fusion_data.correction_offset >= 1.0f) {
                    // 校正完成，切换到融合模式
                    fusion_data.state = FUSION_STATE_FUSED;
                    fusion_data.correction_offset = 1.0f;
                }
            }
            break;
            
        case FUSION_STATE_ENCODER_ONLY:
        case FUSION_STATE_GPS_ONLY:
        default:
            // 仅使用编码器
            delta_distance = encoder_distance_m;
            break;
    }
    
    // 更新融合距离
    fusion_data.fused_distance += delta_distance;
    
    // 保存当前增量
    fusion_data.last_gps_distance = gps_distance_m;
    fusion_data.last_encoder_distance = encoder_distance_m;
}

float Seeder_Fusion_GetDistance(void) {
    return fusion_data.fused_distance;
}

float Seeder_Fusion_GetDelta(void) {
    return fusion_data.fused_distance - fusion_data.last_fused_distance;
}

Fusion_State_t Seeder_Fusion_GetState(void) {
    return fusion_data.state;
}

// ========== 播种控制 ==========

void Seeder_TriggerPlanting(void) {
    GPS_Data_t current_gps;
    bool has_gps = GPS_GetData(&current_gps) && current_gps.valid;
    
    double plant_lat = 0.0;
    double plant_lon = 0.0;
    
    if (has_gps) {
        plant_lat = current_gps.latitude;
        plant_lon = current_gps.longitude;
    }
    
    // 计算需要的步数
    uint32_t steps = Seeder_CalculateStepsForPlanting(seeder_config.plant_spacing);
    
    // 计算电机延迟 (基于当前速度)
    float delay_us = Seeder_CalculateMotorDelay(seeder_status.current_speed);
    
    // 驱动步进电机
    Stepper_Steps(&main_motor, steps, (uint32_t)delay_us);
    
    // 更新统计
    seeder_status.total_seeds++;
    
    // 重置补种状态
    seeder_calc.replant_state = REPLANT_STATE_WAITING;
    seeder_calc.retry_attempts = 0;
    
    // 记录待补种位置
    if (has_gps) {
        seeder_calc.pending_replant_lat = plant_lat;
        seeder_calc.pending_replant_lon = plant_lon;
    }
    
    // 触发播种事件
    if (seed_event_callback != NULL && has_gps) {
        seed_event_callback(SEED_EVENT_PLANT, plant_lat, plant_lon);
    }
    
    // 记录播种（暂时标记为正常，等待检测结果）
    if (has_gps) {
        Seeder_AddRecord(plant_lat, plant_lon, SEED_STATUS_NORMAL);
    }
}

void Seeder_TriggerReplantImmediate(void) {
    GPS_Data_t current_gps;
    bool has_gps = GPS_GetData(&current_gps) && current_gps.valid;
    
    // 立即触发补种
    seeder_state = SEEDER_STATE_REPLANTING;
    
    if (state_callback != NULL) {
        state_callback(seeder_state);
    }
    
    // 计算补种需要的步数
    uint32_t steps = Seeder_CalculateStepsForPlanting(seeder_config.plant_spacing);
    
    // 使用辅助电机进行补种（立即补种）
    Stepper_Steps(&aux_motor, steps, 1000);  // 固定延迟
    
    // 更新统计 - 补种也计入总播种数
    seeder_status.replanted_seeds++;
    seeder_status.total_seeds++;
    seeder_status.retry_attempts++;
    
    // 记录补种事件
    if (has_gps) {
        // 检查是否有附近的记录需要更新
        int16_t nearby_index = Seeder_FindNearbyRecord(
            current_gps.latitude, current_gps.longitude, 
            SAME_POSITION_DISTANCE_M
        );
        
        if (nearby_index >= 0) {
            // 找到附近的记录，更新状态为补种成功
            Seeder_UpdateRecordStatus(nearby_index, SEED_STATUS_REPLANTED);
        } else {
            // 没有找到，新增记录
            Seeder_AddRecord(current_gps.latitude, current_gps.longitude, SEED_STATUS_REPLANTED);
        }
        
        if (seed_event_callback != NULL) {
            seed_event_callback(SEED_EVENT_REPLANT, current_gps.latitude, current_gps.longitude);
        }
    }
    
    // 清除待补种标志
    Seeder_ClearPendingReplant();
    
    // 恢复播种状态
    seeder_state = SEEDER_STATE_SEEDING;
    seeder_calc.replant_state = REPLANT_STATE_COMPLETED;
    
    if (state_callback != NULL) {
        state_callback(seeder_state);
    }
}

void Seeder_TriggerRetry(void) {
    // 多转一个齿位尝试补种
    uint32_t retry_steps = Seeder_CalculateStepsForRetry(REPLANT_RETRY_STEPS);
    
    // 使用主电机多转一个齿位
    Stepper_Steps(&main_motor, retry_steps, 1000);
    
    seeder_calc.retry_attempts++;
    seeder_status.retry_attempts++;
    
    // 触发重试事件
    GPS_Data_t current_gps;
    if (GPS_GetData(&current_gps) && current_gps.valid && seed_event_callback != NULL) {
        seed_event_callback(SEED_EVENT_RETRY, current_gps.latitude, current_gps.longitude);
    }
    
    // 重新等待检测结果
    seeder_calc.replant_state = REPLANT_STATE_WAITING;
}

void Seeder_HandleSeedDetection(bool detected) {
    if (seeder_state != SEEDER_STATE_SEEDING) {
        return;
    }
    
    if (seeder_calc.replant_state != REPLANT_STATE_WAITING) {
        return;
    }
    
    GPS_Data_t current_gps;
    bool has_gps = GPS_GetData(&current_gps) && current_gps.valid;
    
    if (detected) {
        // 种子正常下落
        seeder_calc.replant_state = REPLANT_STATE_COMPLETED;
        
        // 如果有重试，更新记录状态
        if (seeder_calc.retry_attempts > 0 && has_gps) {
            int16_t nearby_index = Seeder_FindNearbyRecord(
                current_gps.latitude, current_gps.longitude,
                SAME_POSITION_DISTANCE_M
            );
            if (nearby_index >= 0) {
                // 重试成功，标记为补种成功
                Seeder_UpdateRecordStatus(nearby_index, SEED_STATUS_REPLANTED);
                seeder_status.replanted_seeds++;
            }
        }
    } else {
        // 漏播检测
        
        if (seeder_calc.retry_attempts == 0) {
            // 第一次漏播，立即尝试多转一个齿位
            seeder_calc.replant_state = REPLANT_STATE_RETRYING;
            
            // 触发重试
            Seeder_TriggerRetry();
            
            // 触发漏播事件
            if (has_gps && seed_event_callback != NULL) {
                seed_event_callback(SEED_EVENT_MISS, current_gps.latitude, current_gps.longitude);
            }
        } else {
            // 重试后仍失败，记录为最终漏播
            seeder_calc.replant_state = REPLANT_STATE_COMPLETED;
            seeder_status.missed_seeds++;
            
            // 记录最终失败
            if (has_gps) {
                // 查找附近记录并更新
                int16_t nearby_index = Seeder_FindNearbyRecord(
                    current_gps.latitude, current_gps.longitude,
                    SAME_POSITION_DISTANCE_M
                );
                
                if (nearby_index >= 0) {
                    // 更新现有记录状态
                    Seeder_UpdateRecordStatus(nearby_index, SEED_STATUS_RETRY_FAILED);
                } else {
                    // 没有找到，新增记录
                    Seeder_AddRecord(current_gps.latitude, current_gps.longitude, SEED_STATUS_RETRY_FAILED);
                }
            }
            
            // 触发漏播事件
            if (has_gps && seed_event_callback != NULL) {
                seed_event_callback(SEED_EVENT_MISS, current_gps.latitude, current_gps.longitude);
            }
            
            // 设置待补种标志（将在主循环中立即触发）
            seeder_calc.pending_replant = true;
            if (has_gps) {
                seeder_calc.pending_replant_lat = current_gps.latitude;
                seeder_calc.pending_replant_lon = current_gps.longitude;
            }
        }
    }
}

// ========== 导航功能 ==========

void Seeder_StartNewRow(void) {
    // 开始新行时重置行距离
    seeder_calc.total_row_distance = 0.0f;
    
    // 更新导航数据
    navigation_data.row_number++;
    navigation_data.row_length_remaining = seeder_config.row_length;
    navigation_data.at_turn_point = false;
    navigation_data.turning = false;
}

void Seeder_CheckTurnPoint(void) {
    if (seeder_state != SEEDER_STATE_SEEDING) {
        return;
    }
    
    // 检查是否到达行尾
    if (seeder_calc.total_row_distance >= seeder_config.row_length) {
        // 到达转向点
        navigation_data.at_turn_point = true;
        
        GPS_Data_t current_gps;
        bool has_gps = GPS_GetData(&current_gps) && current_gps.valid;
        
        // 记录当前行终点
        if (has_gps) {
            navigation_data.row_end_lat = current_gps.latitude;
            navigation_data.row_end_lon = current_gps.longitude;
            
            // 计算下一行起点
            Seeder_CalculateNextRowStart(
                current_gps.latitude, current_gps.longitude,
                row_start_lat, row_start_lon,
                current_gps.heading,
                seeder_config.row_spacing,
                &navigation_data.next_row_start_lat,
                &navigation_data.next_row_start_lon
            );
            
            // 设定目标航向
            Seeder_SetTargetHeadingForNextRow(current_gps.heading);
            
            // 记录转向点
            Seeder_AddRecord(current_gps.latitude, current_gps.longitude, SEED_STATUS_TURN_POINT);
            
            if (seed_event_callback != NULL) {
                seed_event_callback(SEED_EVENT_TURN, current_gps.latitude, current_gps.longitude);
            }
        }
        
        // 触发转向
        Seeder_TriggerTurn();
    }
}

void Seeder_TriggerTurn(void) {
    if (navigation_data.turning) {
        return;
    }
    
    navigation_data.turning = true;
    seeder_state = SEEDER_STATE_TURNING;
    
    if (state_callback != NULL) {
        state_callback(seeder_state);
    }
    
    // 调用转向回调（用户需要实现具体的转向逻辑）
    if (turn_callback != NULL) {
        turn_callback();
    }
    
    // 这里简化处理：标记转向完成
    // 实际应用中需要根据转向机构完成状态来调用 Seeder_CompleteTurn
}

void Seeder_CompleteTurn(void) {
    if (!navigation_data.turning) {
        return;
    }
    
    navigation_data.turning = false;
    navigation_data.at_turn_point = false;
    
    // 更新行起始位置
    row_start_lat = navigation_data.next_row_start_lat;
    row_start_lon = navigation_data.next_row_start_lon;
    seeder_status.current_row_start_lat = row_start_lat;
    seeder_status.current_row_start_lon = row_start_lon;
    
    // 重置行距离
    current_row_gps_distance = 0.0f;
    
    // 开始新行
    Seeder_StartNewRow();
    
    // 重置融合距离
    Seeder_Fusion_Init();
    
    // 重置编码器
    Encoder_ResetPulseCount();
    
    // 恢复播种状态
    seeder_state = SEEDER_STATE_SEEDING;
    
    if (state_callback != NULL) {
        state_callback(seeder_state);
    }
}

// 计算下一行起点
// 使用当前航向和行距计算垂直于当前航向的偏移
void Seeder_CalculateNextRowStart(double current_lat, double current_lon, 
                                    double row_start_lat, double row_start_lon,
                                    float current_heading, float row_spacing_cm,
                                    double *next_lat, double *next_lon) {
    if (next_lat == NULL || next_lon == NULL) {
        return;
    }
    
    // 计算当前航向的垂直方向（向右转向）
    // 转向90度作为下一行的偏移方向
    float offset_heading = current_heading + 90.0f;
    if (offset_heading >= 360.0f) {
        offset_heading -= 360.0f;
    }
    
    // 转换为弧度
    double lat_rad = current_lat * PI / 180.0;
    double heading_rad = offset_heading * PI / 180.0;
    
    // 行距（米）
    float distance_m = row_spacing_cm / 100.0f;
    
    // 计算角度变化（使用Haversine逆公式的简化版）
    double delta_lat = (distance_m / EARTH_RADIUS) * cos(heading_rad);
    double delta_lon = (distance_m / EARTH_RADIUS) * sin(heading_rad) / cos(lat_rad);
    
    // 转换回十进制度数
    *next_lat = current_lat + delta_lat * 180.0 / PI;
    *next_lon = current_lon + delta_lon * 180.0 / PI;
    
    printf("[NAV] Next row start calculated: (%.6f, %.6f)\n", *next_lat, *next_lon);
    printf("[NAV] Current heading: %.1f, Offset heading: %.1f\n", current_heading, offset_heading);
}

void Seeder_SetTargetHeadingForNextRow(float current_heading) {
    // 下一行的目标航向与当前航向相反（180度）
    float target_heading = current_heading + 180.0f;
    if (target_heading >= 360.0f) {
        target_heading -= 360.0f;
    }
    
    navigation_data.target_heading = target_heading;
    navigation_data.current_heading = current_heading;
    
    printf("[NAV] Target heading set to: %.1f (current: %.1f)\n", target_heading, current_heading);
}

float Seeder_CalculateHeading(double lat1, double lon1, double lat2, double lon2) {
    // 计算两点之间的航向角（0-360度）
    double lat1_rad = lat1 * PI / 180.0;
    double lon1_rad = lon1 * PI / 180.0;
    double lat2_rad = lat2 * PI / 180.0;
    double lon2_rad = lon2 * PI / 180.0;
    
    double dlon = lon2_rad - lon1_rad;
    
    double y = sin(dlon) * cos(lat2_rad);
    double x = cos(lat1_rad) * sin(lat2_rad) - 
               sin(lat1_rad) * cos(lat2_rad) * cos(dlon);
    
    double heading_rad = atan2(y, x);
    double heading_deg = heading_rad * 180.0 / PI;
    
    // 转换为0-360度
    if (heading_deg < 0) {
        heading_deg += 360.0;
    }
    
    return (float)heading_deg;
}

float Seeder_GetHeadingDifference(float heading1, float heading2) {
    // 计算两个航向角的差值（-180到180度）
    float diff = heading2 - heading1;
    
    while (diff > 180.0f) {
        diff -= 360.0f;
    }
    while (diff < -180.0f) {
        diff += 360.0f;
    }
    
    return diff;
}

// ========== 记录管理（优化版）==========

bool Seeder_AddRecord(double lat, double lon, Seed_Status_t status) {
    // 首先检查是否有附近的记录
    int16_t nearby_index = Seeder_FindNearbyRecord(lat, lon, SAME_POSITION_DISTANCE_M);
    
    if (nearby_index >= 0) {
        // 找到附近的记录，更新状态而不是新增
        return Seeder_UpdateRecordStatus(nearby_index, status);
    }
    
    // 没有找到附近的记录，新增记录
    if (seed_records.count >= MAX_SEED_RECORDS) {
        // 缓冲区已满，使用循环覆盖
        seed_records.write_index = seed_records.write_index % MAX_SEED_RECORDS;
    }
    
    Seed_Record_Extended_t *record = &seed_records.records[seed_records.write_index];
    record->latitude = lat;
    record->longitude = lon;
    record->status = status;
    record->row_number = navigation_data.row_number;
    record->sequence_number = seed_records.sequence_number++;
    record->timestamp = to_ms_since_boot(get_absolute_time());
    
    // 估算GPS精度
    GPS_Data_t current_gps;
    if (GPS_GetData(&current_gps) && current_gps.valid) {
        record->gps_accuracy = 10.0f / (float)current_gps.satellites;
    } else {
        record->gps_accuracy = 99.9f;  // 高精度误差表示不可靠
    }
    
    seed_records.write_index++;
    if (seed_records.count < MAX_SEED_RECORDS) {
        seed_records.count++;
    }
    
    return true;
}

bool Seeder_UpdateRecordStatus(uint16_t record_index, Seed_Status_t new_status) {
    if (record_index >= seed_records.count) {
        return false;
    }
    
    Seed_Record_Extended_t *record = &seed_records.records[record_index];
    
    // 状态转换逻辑
    switch (record->status) {
        case SEED_STATUS_NORMAL:
            // 正常状态可以转换为任何状态
            record->status = new_status;
            break;
            
        case SEED_STATUS_MISSED:
            // 漏播状态可以转换为补种成功或重试失败
            if (new_status == SEED_STATUS_REPLANTED || 
                new_status == SEED_STATUS_RETRY_FAILED) {
                record->status = new_status;
            }
            break;
            
        case SEED_STATUS_REPLANTED:
        case SEED_STATUS_RETRY_FAILED:
        case SEED_STATUS_TURN_POINT:
            // 最终状态不允许更改
            break;
    }
    
    return true;
}

int16_t Seeder_FindNearbyRecord(double lat, double lon, float max_distance_m) {
    // 从最新的记录开始查找（最多查找最近的10条记录）
    int16_t start_index = seed_records.count - 1;
    int16_t end_index = start_index - 10;
    if (end_index < 0) end_index = 0;
    
    for (int16_t i = start_index; i >= end_index; i--) {
        if (i < 0) break;
        
        Seed_Record_Extended_t *record = &seed_records.records[i];
        float distance = Seeder_CalculateDistance(lat, lon, record->latitude, record->longitude);
        
        if (distance <= max_distance_m) {
            // 找到附近的记录
            printf("[RECORD] Found nearby record: index=%d, distance=%.2fm\n", i, distance);
            return i;
        }
    }
    
    return -1;  // 没有找到
}

bool Seeder_IsSamePosition(double lat1, double lon1, double lat2, double lon2) {
    float distance = Seeder_CalculateDistance(lat1, lon1, lat2, lon2);
    return distance <= SAME_POSITION_DISTANCE_M;
}

void Seeder_ClearRecords(void) {
    memset(&seed_records, 0, sizeof(Seed_Record_Buffer_t));
    seed_records.sequence_number = 1;
}

uint16_t Seeder_GetRecordCount(void) {
    return seed_records.count;
}

Seed_Record_Extended_t* Seeder_GetRecord(uint16_t index) {
    if (index >= seed_records.count) {
        return NULL;
    }
    return &seed_records.records[index];
}

// ========== 回调函数设置 ==========

void Seeder_SetStateCallback(SeederStateCallback callback) {
    state_callback = callback;
}

void Seeder_SetSeedEventCallback(SeedEventCallback callback) {
    seed_event_callback = callback;
}

void Seeder_SetTurnCallback(TurnCallback callback) {
    turn_callback = callback;
}
