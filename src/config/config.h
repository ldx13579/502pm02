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

// 电机编码器配置 (行进轮)
#define ENCODER_A_PIN     14
#define ENCODER_B_PIN     15
#define ENCODER_PPR       200      // 编码器每转脉冲数
#define WHEEL_DIAMETER_CM 50.0f    // 行进轮直径 (厘米)

// 地轮测速配置 (高精度)
#define GROUND_WHEEL_ENCODER_A_PIN 16  // 地轮编码器A相
#define GROUND_WHEEL_ENCODER_B_PIN 17  // 地轮编码器B相
#define GROUND_WHEEL_ENCODER_PPR 400  // 地轮编码器每转脉冲数 (更高精度)
#define GROUND_WHEEL_DIAMETER_CM 30.0f  // 地轮直径 (厘米)
#define SPEED_FILTER_ALPHA 0.2f     // 速度滤波系数

// 红外对射传感器配置
#define IR_SENSOR_LEFT_PIN  8
#define IR_SENSOR_RIGHT_PIN 9

// SD卡SPI配置
#define SD_SPI_ID         spi0
#define SD_SCK_PIN        10
#define SD_MOSI_PIN       11
#define SD_MISO_PIN       12
#define SD_CS_PIN         13

// OV7670摄像头配置
#define OV7670_SDA_PIN    18     // I2C SDA
#define OV7670_SCL_PIN    19     // I2C SCL
#define OV7670_VSYNC_PIN  20     // 场同步
#define OV7670_HREF_PIN   21     // 行有效
#define OV7670_PCLK_PIN    22     // 像素时钟
#define OV7670_D0_PIN      0      // 数据引脚从GP0开始 (需要调整)

// 摄像头参数
#define OV7670_XCLK_PIN   26     // 摄像头时钟输出
#define OV7670_RESET_PIN  27     // 复位引脚
#define OV7670_PWDN_PIN   28     // 掉电引脚

// 图像参数
#define IMAGE_WIDTH        160    // 图像宽度
#define IMAGE_HEIGHT       120    // 图像高度
#define IMAGE_ROI_Y_START   40    // 感兴趣区域起始行
#define IMAGE_ROI_Y_HEIGHT  80     // 感兴趣区域高度
#define IMAGE_BINARY_THRESHOLD 128  // 二值化阈值

// PID控制器配置
#define PID_KP_DEFAULT     2.0f   // 默认比例增益
#define PID_KI_DEFAULT     0.1f   // 默认积分增益
#define PID_KD_DEFAULT     0.5f   // 默认微分增益
#define PID_OUTPUT_MAX     10.0f  // 最大输出 (度)
#define PID_OUTPUT_MIN     -10.0f // 最小输出 (度)
#define PID_INTEGRAL_MAX   50.0f  // 积分项最大值
#define PID_DEAD_ZONE      0.5f   // 死区 (厘米)

// 行线纠偏目标
#define TARGET_DEVIATION_CM  0.0f   // 目标偏差 (中心)
#define MAX_DEVIATION_CM     5.0f   // 最大允许偏差
#define TARGET_ACCURACY_CM  1.0f   // 目标精度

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

// 转向执行器配置 (舵机/转向电机)
#define STEERING_PWM_PIN        21      // 转向执行器PWM输出引脚
#define STEERING_ENABLE_PIN     22      // 转向使能引脚
#define STEERING_PWM_SLICE      3       // PWM切片号
#define STEERING_PWM_CHANNEL    0       // PWM通道

// 转向执行器参数
#define STEERING_CENTER_US      1500    // 中心位置脉宽 (微秒)
#define STEERING_MAX_LEFT_US    2000    // 最大左转向脉宽
#define STEERING_MAX_RIGHT_US   1000    // 最大右转向脉宽
#define STEERING_MAX_ANGLE      15.0f   // 最大转向角度 (度)
#define STEERING_MIN_ANGLE      -15.0f  // 最小转向角度 (度)
#define STEERING_SMOOTHING      0.2f    // 转向平滑系数

// 转向控制寄存器 (模拟寄存器接口)
#define STEERING_REG_TARGET_ANGLE   0x00    // 目标角度寄存器
#define STEERING_REG_CURRENT_ANGLE  0x01    // 当前角度寄存器
#define STEERING_REG_ENABLE         0x02    // 使能寄存器
#define STEERING_REG_STATUS         0x03    // 状态寄存器
#define STEERING_REG_MAX_LEFT       0x04    // 最大左限制
#define STEERING_REG_MAX_RIGHT      0x05    // 最大右限制
#define STEERING_REG_KP             0x06    // 转向KP参数
#define STEERING_REG_KI             0x07    // 转向KI参数
#define STEERING_REG_KD             0x08    // 转向KD参数

// 转向状态标志
#define STEERING_STATUS_ENABLED     0x01
#define STEERING_STATUS_MOVING      0x02
#define STEERING_STATUS_AT_TARGET   0x04
#define STEERING_STATUS_FAULT       0x08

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

// 机器视觉状态
typedef enum {
    VISION_STATE_IDLE,
    VISION_STATE_INITIALIZING,
    VISION_STATE_CAPTURING,
    VISION_STATE_PROCESSING,
    VISION_STATE_RUNNING,
    VISION_STATE_ERROR
} Vision_State_t;

// 转向执行器状态
typedef enum {
    STEERING_STATE_IDLE,
    STEERING_STATE_INITIALIZING,
    STEERING_STATE_READY,
    STEERING_STATE_MOVING,
    STEERING_STATE_AT_TARGET,
    STEERING_STATE_ERROR
} Steering_State_t;

// 转向执行器数据结构
typedef struct {
    Steering_State_t state;          // 当前状态
    
    float target_angle;              // 目标角度 (度)
    float current_angle;             // 当前角度 (度)
    float last_angle;                // 上次角度 (度)
    
    float max_left_angle;            // 最大左转向角度
    float max_right_angle;           // 最大右转向角度
    
    float smoothing_factor;          // 平滑因子
    
    uint32_t center_pulse_us;        // 中心脉宽
    uint32_t max_left_pulse_us;      // 最大左转向脉宽
    uint32_t max_right_pulse_us;     // 最大右转向脉宽
    
    uint8_t status_flags;            // 状态标志
    
    bool enabled;                     // 是否使能
    bool at_target;                   // 是否到达目标
    
    // 控制寄存器 (模拟硬件寄存器接口)
    float reg_target_angle;          // 目标角度寄存器
    float reg_current_angle;         // 当前角度寄存器
    uint8_t reg_enable;              // 使能寄存器
    uint8_t reg_status;              // 状态寄存器
    float reg_max_left;              // 最大左限制
    float reg_max_right;             // 最大右限制
    float reg_kp;                    // 转向KP
    float reg_ki;                    // 转向KI
    float reg_kd;                    // 转向KD
} Steering_Actuator_t;

// PID控制器数据结构
typedef struct {
    float kp;                    // 比例增益
    float ki;                    // 积分增益
    float kd;                    // 微分增益
    
    float setpoint;              // 目标值
    float input;                 // 当前值
    float output;                // 输出值
    
    float integral;              // 积分项
    float last_error;           // 上次误差
    float derivative;            // 微分项
    
    float output_max;           // 最大输出
    float output_min;           // 最小输出
    float integral_max;         // 积分项最大值
    float dead_zone;            // 死区
    
    uint32_t last_update_time;   // 上次更新时间
} PID_Controller_t;

// 行线检测结果
typedef struct {
    float deviation_cm;           // 偏差 (厘米)
    float confidence;             // 检测置信度
    bool detected;             // 是否检测到行线
    uint16_t line_position;     // 行线在图像中的位置
    float angle;              // 行线角度
} Line_Detection_Result_t;

// 编码器数据结构
typedef struct {
    int32_t pulse_count;         // 脉冲计数
    int32_t last_pulse_count;    // 上次脉冲计数
    float distance_cm;           // 累计距离 (厘米)
    float speed_cm_s;            // 当前速度 (厘米/秒)
    uint32_t last_update_time;   // 上次更新时间
    bool direction;              // 旋转方向
} Encoder_Data_t;

// 地轮测速数据结构 (高精度)
typedef struct {
    int32_t pulse_count;         // 脉冲计数
    int32_t last_pulse_count;    // 上次脉冲计数
    
    float distance_cm;           // 累计距离 (厘米)
    float speed_cm_s;            // 当前速度 (厘米/秒)
    float speed_kmh;           // 当前速度 (公里/小时)
    float filtered_speed_cm_s;  // 滤波后的速度
    float filtered_speed_kmh; // 滤波后的速度
    
    uint32_t last_update_time;   // 上次更新时间
    uint32_t pulse_timestamp;      // 脉冲时间戳
    
    bool direction;              // 旋转方向
    bool valid;                // 数据有效性
} Ground_Wheel_Data_t;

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
    
    // 视觉纠偏
    float vision_correction;     // 视觉纠偏输出
    bool vision_active;          // 视觉是否激活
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
extern Ground_Wheel_Data_t ground_wheel_data;
extern PID_Controller_t pid_controller;
extern Line_Detection_Result_t line_detection_result;
extern Vision_State_t vision_state;
extern Steering_Actuator_t steering_actuator;

// 函数声明
void Config_Init(void);
void Config_SetRowSpacing(float spacing);
void Config_SetPlantSpacing(float spacing);
void Config_SetRowLength(float length);
void Config_ResetToDefaults(void);

// 辅助函数
const char* Config_GetSeedStatusString(Seed_Status_t status);

#endif // CONFIG_H
