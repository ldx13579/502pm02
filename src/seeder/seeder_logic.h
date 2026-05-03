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
    SEEDER_STATE_ERROR          // 错误
} Seeder_State_t;

// 播种事件类型
typedef enum {
    SEED_EVENT_NONE,
    SEED_EVENT_PLANT,           // 正常播种
    SEED_EVENT_MISS,            // 漏播
    SEED_EVENT_REPLANT          // 补种
} Seed_Event_t;

// 播种位置记录
#define MAX_SEED_RECORDS 1000

typedef struct {
    Seed_Record_t records[MAX_SEED_RECORDS];
    uint16_t count;
    uint16_t write_index;
} Seed_Record_Buffer_t;

// 播种计算参数
typedef struct {
    double last_latitude;       // 上一次播种位置纬度
    double last_longitude;      // 上一次播种位置经度
    float distance_traveled;    // 累计行进距离 (米)
    float distance_to_next_seed; // 到下一次播种的距离 (厘米)
    uint32_t last_seed_time;    // 上一次播种时间戳
    uint8_t consecutive_misses; // 连续漏播次数
    bool need_replant;          // 是否需要补种
    double replant_lat;         // 补种位置纬度
    double replant_lon;         // 补种位置经度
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

// 核心计算函数
float Seeder_CalculateDistance(double lat1, double lon1, double lat2, double lon2);
uint32_t Seeder_CalculateStepsForPlanting(float plant_spacing_cm);
float Seeder_CalculateMotorDelay(float speed_kmh);

// 播种控制函数
void Seeder_TriggerPlanting(void);
void Seeder_TriggerReplant(void);
void Seeder_HandleSeedDetection(bool detected);

// 记录管理函数
bool Seeder_AddRecord(double lat, double lon, bool planted, bool is_replant);
void Seeder_ClearRecords(void);
uint16_t Seeder_GetRecordCount(void);
Seed_Record_t* Seeder_GetRecord(uint16_t index);

// 状态回调函数指针类型
typedef void (*SeederStateCallback)(Seeder_State_t state);
typedef void (*SeedEventCallback)(Seed_Event_t event, double lat, double lon);

void Seeder_SetStateCallback(SeederStateCallback callback);
void Seeder_SetSeedEventCallback(SeedEventCallback callback);

#endif // SEEDER_LOGIC_H
