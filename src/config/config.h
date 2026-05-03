#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>

// GPS模块配置
#define GPS_UART_ID       uart0
#define GPS_TX_PIN        0
#define GPS_RX_PIN        1
#define GPS_BAUD_RATE     9600

// 步进电机配置 (A4988驱动器)
#define STEPPER_STEP_PIN  2
#define STEPPER_DIR_PIN   3
#define STEPPER_ENABLE_PIN 4

// 辅助电机配置 (补种用)
#define AUX_STEP_PIN      5
#define AUX_DIR_PIN       6
#define AUX_ENABLE_PIN    7

// 电机编码器配置
#define ENCODER_A_PIN     14
#define ENCODER_B_PIN     15
#define ENCODER_PPR       200      // 编码器每转脉冲数
#define WHEEL_DIAMETER_CM 50.0f    // 行进轮直径 (厘米)

// 红外对射传感器配置
#define IR_SENSOR_LEFT_PIN  8
#define IR_SENSOR_RIGHT_PIN 9

// SD卡SPI配置
#define SD_SPI_ID         spi0
#define SD_SCK_PIN        10
#define SD_MOSI_PIN       11
#define SD_MISO_PIN       12
#define SD_CS_PIN         13

// 播种参数配置
#define DEFAULT_ROW_SPACING     50.0f   // 默认行距 (厘米)
#define DEFAULT_PLANT_SPACING   20.0f   // 默认株距 (厘米)
#define SEEDER_DISK_TEETH       12       // 播种盘齿数
#define STEPS_PER_REVOLUTION    200      // 步进电机每转步数
#define MICROSTEPS              16       // 细分数

// 漏播检测配置
#define MAX_MISS_SEEDS          1        // 连续漏播次数阈值 (改为1次即触发)
#define SEED_DETECTION_TIMEOUT  500      // 种子检测超时时间 (毫秒)
#define REPLANT_RETRY_STEPS     1        // 补种尝试多转的齿位数

// GPS导航配置
#define ROW_LENGTH_METERS       100.0f   // 默认作业行长度 (米)
#define TURN_RADIUS_METERS      5.0f     // 转弯半径 (米)
#define HEADING_TOLERANCE_DEG   5.0f     // 航向容差 (度)

// 距离融合配置
#define FUSION_ALPHA_DEFAULT    0.3f     // 指数滑动平均的alpha值 (0-1)
#define FUSION_MIN_SATELLITES   4        // 融合GPS的最小卫星数
#define FUSION_GPS_WEIGHT_HIGH  0.7f     // GPS信号好时的权重
#define FUSION_GPS_WEIGHT_LOW   0.2f     // GPS信号差时的权重
#define FUSION_CORRECTION_RATE  0.05f    // GPS恢复后的校正速率

// 同一位置检测阈值
#define SAME_POSITION_DISTANCE_M 0.5f     // 认为是同一位置的最大距离 (米)

// GPS数据更新间隔
#define GPS_UPDATE_INTERVAL     1000     // GPS数据更新间隔 (毫秒)

// 状态LED
#define STATUS_LED_PIN          25       // Pico板载LED

// 播种状态标记 (用于CSV和热图)
typedef enum {
    SEED_STATUS_NORMAL = 0,      // 正常播种
    SEED_STATUS_MISSED = 1,      // 漏播
    SEED_STATUS_REPLANTED = 2,   // 补种成功
    SEED_STATUS_RETRY_FAILED = 3,// 重试后仍失败
    SEED_STATUS_TURN_POINT = 4   // 转向节点标记
} Seed_Status_t;

// 距离融合状态
typedef enum {
    FUSION_STATE_GPS_ONLY,       // 仅使用GPS
    FUSION_STATE_ENCODER_ONLY,   // 仅使用编码器
    FUSION_STATE_FUSED,          // 融合模式
    FUSION_STATE_CORRECTING      // GPS恢复后校正中
} Fusion_State_t;

// 编码器数据结构
typedef struct {
    int32_t pulse_count;         // 脉冲计数
    int32_t last_pulse_count;    // 上次脉冲计数
    float distance_cm;           // 累计距离 (厘米)
    float speed_cm_s;            // 当前速度 (厘米/秒)
    uint32_t last_update_time;   // 上次更新时间
    bool direction;              // 旋转方向
} Encoder_Data_t;

// 导航数据结构
typedef struct {
    float current_heading;       // 当前航向 (度)
    float target_heading;        // 目标航向 (度)
    float row_length_remaining;  // 剩余作业行长度 (米)
    bool at_turn_point;          // 是否到达转向点
    bool turning;                // 是否正在转向
    uint8_t row_number;          // 当前作业行数
    
    // 转向导航
    double next_row_start_lat;   // 下一行起点纬度
    double next_row_start_lon;   // 下一行起点经度
    double row_end_lat;          // 当前行终点纬度
    double row_end_lon;          // 当前行终点经度
} Navigation_Data_t;

// 距离融合数据结构
typedef struct {
    Fusion_State_t state;        // 融合状态
    float fused_distance;        // 融合后的距离 (米)
    float last_gps_distance;     // 上次GPS距离 (米)
    float last_encoder_distance; // 上次编码器距离 (米)
    float last_fused_distance;   // 上次融合距离 (米)
    float alpha;                 // 指数滑动平均系数
    float gps_weight;            // GPS权重
    float encoder_offset;        // 编码器偏移补偿
    float correction_offset;     // 校正偏移 (GPS恢复时使用)
    bool gps_was_good;           // 上次GPS是否良好
} Fusion_Data_t;

// 数据结构定义
typedef struct {
    double latitude;           // 纬度 (度)
    double longitude;          // 经度 (度)
    float speed;               // 速度 (km/h)
    float altitude;            // 海拔 (米)
    float heading;             // 航向 (度)
    uint8_t satellites;        // 卫星数量
    bool valid;                // 数据有效性
    uint32_t timestamp;        // 时间戳
} GPS_Data_t;

typedef struct {
    float row_spacing;         // 行距 (厘米)
    float plant_spacing;       // 株距 (厘米)
    float row_length;          // 作业行长度 (米)
    uint16_t steps_per_rev;    // 每转步数
    uint8_t microsteps;         // 细分数
} Seeder_Config_t;

typedef struct {
    uint32_t total_seeds;      // 总播种数 (包括补种)
    uint32_t missed_seeds;      // 漏播数 (最终结果)
    uint32_t replanted_seeds;   // 补种成功数
    uint32_t retry_attempts;    // 补种尝试次数
    float current_speed;        // 当前行进速度
    double start_lat;           // 起始纬度
    double start_lon;           // 起始经度
    double current_row_start_lat; // 当前行起始纬度
    double current_row_start_lon; // 当前行起始经度
    uint32_t operation_time;    // 作业时间 (秒)
} Seeder_Status_t;

// 扩展的播种记录结构 (用于CSV)
typedef struct {
    double latitude;
    double longitude;
    Seed_Status_t status;       // 播种状态
    uint8_t row_number;         // 作业行号
    uint32_t sequence_number;   // 序号
    uint32_t timestamp;
    float gps_accuracy;         // GPS精度估算
} Seed_Record_Extended_t;

// 全局配置变量声明
extern Seeder_Config_t seeder_config;
extern Seeder_Status_t seeder_status;
extern Encoder_Data_t encoder_data;
extern Navigation_Data_t navigation_data;
extern Fusion_Data_t fusion_data;

// 函数声明
void Config_Init(void);
void Config_SetRowSpacing(float spacing);
void Config_SetPlantSpacing(float spacing);
void Config_SetRowLength(float length);
void Config_ResetToDefaults(void);

// 辅助函数
const char* Config_GetSeedStatusString(Seed_Status_t status);

#endif // CONFIG_H
