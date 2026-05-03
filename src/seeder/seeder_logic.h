#ifndef SEEDER_LOGIC_H
#define SEEDER_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "nmea_parser.h"

// 播种机状态
typedef enum {
    SEEDER_STATE_IDLE,          // 待机
    SEEDER_STATE_READY,         // 准备就绪
    SEEDER_STATE_SEEDING,       // 播种中
    SEEDER_STATE_PAUSED,        // 暂停
    SEEDER_STATE_REPLANTING,    // 补种中
    SEEDER_STATE_TURNING,       // 转向中
    SEEDER_STATE_ERROR          // 错误
} Seeder_State_t;

// 播种事件类型
typedef enum {
    SEED_EVENT_NONE,
    SEED_EVENT_PLANT,           // 正常播种
    SEED_EVENT_MISS,            // 漏播
    SEED_EVENT_RETRY,           // 重试补种
    SEED_EVENT_REPLANT,         // 补种成功
    SEED_EVENT_TURN             // 转向节点
} Seed_Event_t;

// 补种状态
typedef enum {
    REPLANT_STATE_IDLE,
    REPLANT_STATE_WAITING,      // 等待检测结果
    REPLANT_STATE_RETRYING,     // 正在重试
    REPLANT_STATE_COMPLETED     // 完成
} Replant_State_t;

// 播种位置记录
#define MAX_SEED_RECORDS 2000

typedef struct {
    Seed_Record_Extended_t records[MAX_SEED_RECORDS];
    uint16_t count;
    uint16_t write_index;
    uint32_t sequence_number;
} Seed_Record_Buffer_t;

// 播种计算参数
typedef struct {
    double last_latitude;       // 上一次播种位置纬度
    double last_longitude;      // 上一次播种位置经度
    float distance_traveled;    // 累计行进距离 (米)
    float distance_to_next_seed; // 到下一次播种的距离 (厘米)
    float total_row_distance;   // 当前行总距离 (米)
    uint32_t last_seed_time;    // 上一次播种时间戳
    
    // 补种相关
    Replant_State_t replant_state;
    bool pending_replant;       // 是否有待处理的补种
    double pending_replant_lat; // 待补种位置纬度
    double pending_replant_lon; // 待补种位置经度
    uint8_t retry_attempts;     // 重试次数
    
    // 距离来源选择 (已废弃，使用融合模块)
    bool use_gps_distance;      // 是否使用GPS距离
    float encoder_distance_offset; // 编码器距离偏移
} Seeder_Calculation_t;

// 函数声明
void Seeder_Init(void);
void Seeder_Update(void);
void Seeder_Start(void);
void Seeder_Stop(void);
void Seeder_Pause(void);
void Seeder_Resume(void);

Seeder_State_t Seeder_GetState(void);
uint32_t Seeder_GetTotalSeeds(void);
uint32_t Seeder_GetMissedSeeds(void);
uint32_t Seeder_GetReplantedSeeds(void);

// 补种标志检查
bool Seeder_HasPendingReplant(void);
void Seeder_ClearPendingReplant(void);

// 核心计算函数
float Seeder_CalculateDistance(double lat1, double lon1, double lat2, double lon2);
uint32_t Seeder_CalculateStepsForPlanting(float plant_spacing_cm);
uint32_t Seeder_CalculateStepsForRetry(uint8_t teeth_count);
float Seeder_CalculateMotorDelay(float speed_kmh);

// 距离获取（融合GPS和编码器）
float Seeder_GetCurrentDistance(void);
float Seeder_GetCurrentSpeed(void);
void Seeder_UpdateDistanceFusion(float gps_delta_m, float encoder_delta_m, uint8_t satellite_count);

// 距离融合函数
void Seeder_Fusion_Init(void);
void Seeder_Fusion_Update(float gps_distance_m, float encoder_distance_m, bool gps_valid, uint8_t satellites);
float Seeder_Fusion_GetDistance(void);
float Seeder_Fusion_GetDelta(void);
Fusion_State_t Seeder_Fusion_GetState(void);

// 播种控制函数
void Seeder_TriggerPlanting(void);
void Seeder_TriggerReplantImmediate(void);
void Seeder_TriggerRetry(void);
void Seeder_HandleSeedDetection(bool detected);

// 导航相关
void Seeder_StartNewRow(void);
void Seeder_CheckTurnPoint(void);
void Seeder_TriggerTurn(void);
void Seeder_CompleteTurn(void);

// 转向导航计算
void Seeder_CalculateNextRowStart(double current_lat, double current_lon, 
                                    double row_start_lat, double row_start_lon,
                                    float current_heading, float row_spacing_cm,
                                    double *next_lat, double *next_lon);
void Seeder_SetTargetHeadingForNextRow(float current_heading);
float Seeder_CalculateHeading(double lat1, double lon1, double lat2, double lon2);
float Seeder_GetHeadingDifference(float heading1, float heading2);

// 记录管理函数（优化版）
bool Seeder_AddRecord(double lat, double lon, Seed_Status_t status);
bool Seeder_UpdateRecordStatus(uint16_t record_index, Seed_Status_t new_status);
int16_t Seeder_FindNearbyRecord(double lat, double lon, float max_distance_m);
void Seeder_ClearRecords(void);
uint16_t Seeder_GetRecordCount(void);
Seed_Record_Extended_t* Seeder_GetRecord(uint16_t index);

// 辅助函数 - 检查两个位置是否为同一位置
bool Seeder_IsSamePosition(double lat1, double lon1, double lat2, double lon2);

// 状态回调函数指针类型
typedef void (*SeederStateCallback)(Seeder_State_t state);
typedef void (*SeedEventCallback)(Seed_Event_t event, double lat, double lon);
typedef void (*TurnCallback)(void);

void Seeder_SetStateCallback(SeederStateCallback callback);
void Seeder_SetSeedEventCallback(SeedEventCallback callback);
void Seeder_SetTurnCallback(TurnCallback callback);

#endif // SEEDER_LOGIC_H
