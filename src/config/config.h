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
#define MAX_MISS_SEEDS          2        // 连续漏播次数阈值
#define SEED_DETECTION_TIMEOUT  500      // 种子检测超时时间 (毫秒)

// GPS数据更新间隔
#define GPS_UPDATE_INTERVAL     1000     // GPS数据更新间隔 (毫秒)

// 状态LED
#define STATUS_LED_PIN          25       // Pico板载LED

// 数据结构定义
typedef struct {
    double latitude;           // 纬度 (度)
    double longitude;          // 经度 (度)
    float speed;               // 速度 (km/h)
    float altitude;            // 海拔 (米)
    uint8_t satellites;        // 卫星数量
    bool valid;                // 数据有效性
    uint32_t timestamp;        // 时间戳
} GPS_Data_t;

typedef struct {
    float row_spacing;         // 行距 (厘米)
    float plant_spacing;       // 株距 (厘米)
    uint16_t steps_per_rev;    // 每转步数
    uint8_t microsteps;         // 细分数
} Seeder_Config_t;

typedef struct {
    uint32_t total_seeds;      // 总播种数
    uint32_t missed_seeds;      // 漏播数
    uint32_t replanted_seeds;   // 补种数
    float current_speed;        // 当前行进速度
    double start_lat;           // 起始纬度
    double start_lon;           // 起始经度
    uint32_t operation_time;    // 作业时间 (秒)
} Seeder_Status_t;

typedef struct {
    double latitude;
    double longitude;
    bool seed_planted;          // 是否成功播种
    bool is_replant;            // 是否为补种
    uint32_t timestamp;
} Seed_Record_t;

// 全局配置变量声明
extern Seeder_Config_t seeder_config;
extern Seeder_Status_t seeder_status;

// 函数声明
void Config_Init(void);
void Config_SetRowSpacing(float spacing);
void Config_SetPlantSpacing(float spacing);
void Config_ResetToDefaults(void);

#endif // CONFIG_H
