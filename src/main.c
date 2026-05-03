#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "config.h"
#include "nmea_parser.h"
#include "stepper.h"
#include "encoder.h"
#include "seeder_logic.h"
#include "infrared.h"
#include "sd_card.h"

// 状态LED闪烁间隔
#define STATUS_LED_BLINK_INTERVAL 500

// 前一次LED状态时间
static absolute_time_t last_led_time;
static bool led_state = false;

// 前一次状态输出时间
static absolute_time_t last_status_time;

// 前一次SD刷新时间
static absolute_time_t last_sd_flush_time;

// 转向回调函数
static void on_turn_triggered(void) {
    printf("[TURN] Turn triggered at row end!\n");
    
    // 记录转向点
    GPS_Data_t current_gps;
    if (GPS_GetData(&current_gps) && current_gps.valid) {
        SD_WriteTurnPoint(current_gps.latitude, current_gps.longitude, navigation_data.row_number);
    }
    
    // 这里可以添加实际的转向控制逻辑
    // 例如：控制转向电机、暂停播种等
    
    // 简化处理：完成转向
    Seeder_CompleteTurn();
}

// 状态回调函数
static void on_seeder_state_change(Seeder_State_t state) {
    const char *state_str;
    
    switch (state) {
        case SEEDER_STATE_IDLE:
            state_str = "IDLE";
            break;
        case SEEDER_STATE_READY:
            state_str = "READY";
            break;
        case SEEDER_STATE_SEEDING:
            state_str = "SEEDING";
            break;
        case SEEDER_STATE_PAUSED:
            state_str = "PAUSED";
            break;
        case SEEDER_STATE_REPLANTING:
            state_str = "REPLANTING";
            break;
        case SEEDER_STATE_TURNING:
            state_str = "TURNING";
            break;
        case SEEDER_STATE_ERROR:
            state_str = "ERROR";
            break;
        default:
            state_str = "UNKNOWN";
            break;
    }
    
    printf("[STATE] Seeder state changed to: %s\n", state_str);
    
    // 状态改变时刷新SD卡
    if (SD_GetPendingRecordCount() > 0) {
        SD_FlushRecords();
    }
}

// 播种事件回调函数
static void on_seed_event(Seed_Event_t event, double lat, double lon) {
    const char *event_str;
    Seed_Status_t record_status = SEED_STATUS_NORMAL;
    
    switch (event) {
        case SEED_EVENT_PLANT:
            event_str = "PLANT";
            record_status = SEED_STATUS_NORMAL;
            break;
        case SEED_EVENT_MISS:
            event_str = "MISS";
            record_status = SEED_STATUS_MISSED;
            break;
        case SEED_EVENT_RETRY:
            event_str = "RETRY";
            // 重试不立即记录，等待结果
            return;
        case SEED_EVENT_REPLANT:
            event_str = "REPLANT";
            record_status = SEED_STATUS_REPLANTED;
            break;
        case SEED_EVENT_TURN:
            event_str = "TURN";
            record_status = SEED_STATUS_TURN_POINT;
            break;
        default:
            event_str = "UNKNOWN";
            return;
    }
    
    printf("[EVENT] Seed event: %s at (%.6f, %.6f)\n", event_str, lat, lon);
    
    // 写入SD卡记录
    if (event == SEED_EVENT_PLANT || event == SEED_EVENT_MISS || 
        event == SEED_EVENT_REPLANT || event == SEED_EVENT_TURN) {
        Seed_Record_Extended_t record;
        record.latitude = lat;
        record.longitude = lon;
        record.status = record_status;
        record.row_number = navigation_data.row_number;
        record.sequence_number = 0;  // 由SD模块自动分配
        record.timestamp = to_ms_since_boot(get_absolute_time());
        
        // 估算GPS精度
        GPS_Data_t current_gps;
        if (GPS_GetData(&current_gps) && current_gps.valid) {
            record.gps_accuracy = 10.0f / (float)current_gps.satellites;
        } else {
            record.gps_accuracy = 99.9f;
        }
        
        SD_WriteSeedRecord(&record);
    }
}

// 红外传感器检测回调函数
static void on_ir_detection(IR_SensorPosition_t sensor, bool detected) {
    const char *sensor_str = (sensor == IR_SENSOR_LEFT) ? "LEFT" : "RIGHT";
    const char *status_str = detected ? "DETECTED" : "MISSED";
    
    printf("[IR] %s sensor: %s\n", sensor_str, status_str);
    
    // 通知播种逻辑模块
    if (Seeder_GetState() == SEEDER_STATE_SEEDING) {
        Seeder_HandleSeedDetection(detected);
        
        // 如果检测到成功，不需要立即补种
        // 如果检测到失败，播种逻辑会处理重试和补种
    }
}

// 状态LED控制
static void update_status_led(void) {
    Seeder_State_t state = Seeder_GetState();
    uint32_t blink_interval = STATUS_LED_BLINK_INTERVAL;
    
    // 根据状态调整闪烁频率
    switch (state) {
        case SEEDER_STATE_IDLE:
            blink_interval = 1000;  // 慢闪
            break;
        case SEEDER_STATE_READY:
            blink_interval = 500;   // 中速
            break;
        case SEEDER_STATE_SEEDING:
            blink_interval = 200;   // 快闪
            break;
        case SEEDER_STATE_TURNING:
            blink_interval = 150;   // 转向时更快
            break;
        case SEEDER_STATE_ERROR:
            blink_interval = 100;   // 极快闪
            break;
        default:
            blink_interval = 500;
            break;
    }
    
    // 检查是否需要切换LED状态
    if (absolute_time_diff_us(last_led_time, get_absolute_time()) >= blink_interval * 1000) {
        led_state = !led_state;
        gpio_put(STATUS_LED_PIN, led_state);
        last_led_time = get_absolute_time();
    }
}

// 输出系统状态
static void print_system_status(void) {
    // 每2秒输出一次状态
    if (absolute_time_diff_us(last_status_time, get_absolute_time()) < 2000000) {
        return;
    }
    
    last_status_time = get_absolute_time();
    
    GPS_Data_t gps_data;
    bool gps_valid = GPS_GetData(&gps_data);
    
    printf("\n========== SYSTEM STATUS ==========\n");
    printf("Time: %u ms\n", to_ms_since_boot(get_absolute_time()));
    
    if (gps_valid) {
        printf("GPS Status: VALID\n");
        printf("  Latitude:  %.6f\n", gps_data.latitude);
        printf("  Longitude: %.6f\n", gps_data.longitude);
        printf("  Speed:     %.2f km/h\n", gps_data.speed);
        printf("  Heading:   %.1f deg\n", gps_data.heading);
        printf("  Altitude:  %.2f m\n", gps_data.altitude);
        printf("  Satellites: %u\n", gps_data.satellites);
    } else {
        printf("GPS Status: NO FIX\n");
    }
    
    // 编码器状态
    printf("\nEncoder Status:\n");
    printf("  Pulse Count:  %ld\n", Encoder_GetPulseCount());
    printf("  Distance:     %.2f m\n", Encoder_GetDistanceCM() / 100.0f);
    printf("  Speed:        %.2f km/h\n", Encoder_GetSpeedKMH());
    printf("  Direction:    %s\n", Encoder_GetDirection() == ENCODER_DIR_FORWARD ? "Forward" : "Backward");
    printf("  Calibration:  %.3f\n", Encoder_GetCalibrationFactor());
    printf("  GPS Deviation: %.2f%%\n", Encoder_GetGPSEncoderDeviation());
    
    // 距离融合状态
    printf("\nDistance Fusion Status:\n");
    Fusion_State_t fusion_state = Seeder_Fusion_GetState();
    const char *fusion_str;
    switch (fusion_state) {
        case FUSION_STATE_GPS_ONLY:
            fusion_str = "GPS Only";
            break;
        case FUSION_STATE_ENCODER_ONLY:
            fusion_str = "Encoder Only";
            break;
        case FUSION_STATE_FUSED:
            fusion_str = "Fused Mode";
            break;
        case FUSION_STATE_CORRECTING:
            fusion_str = "Correcting";
            break;
        default:
            fusion_str = "Unknown";
            break;
    }
    printf("  State:        %s\n", fusion_str);
    printf("  Fused Dist:   %.2f m\n", Seeder_Fusion_GetDistance());
    
    // 导航状态
    printf("\nNavigation Status:\n");
    printf("  Current Row:   %u\n", navigation_data.row_number);
    printf("  Row Progress:  %.1f/%.1f m\n", 
           seeder_calc.total_row_distance, seeder_config.row_length);
    printf("  At Turn Point: %s\n", navigation_data.at_turn_point ? "YES" : "NO");
    printf("  Turning:       %s\n", navigation_data.turning ? "YES" : "NO");
    printf("  Current Heading: %.1f deg\n", navigation_data.current_heading);
    printf("  Target Heading:  %.1f deg\n", navigation_data.target_heading);
    
    // 播种状态
    printf("\nSeeder Status:\n");
    printf("  Total Seeds:   %u\n", Seeder_GetTotalSeeds());
    printf("  Missed Seeds:  %u\n", Seeder_GetMissedSeeds());
    printf("  Replanted:     %u\n", Seeder_GetReplantedSeeds());
    printf("  Retry Attempts: %u\n", seeder_status.retry_attempts);
    printf("  Current Speed: %.2f km/h\n", seeder_status.current_speed);
    printf("  Distance to Next Seed: %.1f cm\n", seeder_calc.distance_to_next_seed);
    printf("  Pending Replant: %s\n", Seeder_HasPendingReplant() ? "YES" : "NO");
    
    // IR传感器
    printf("\nIR Sensors:\n");
    printf("  Left:  Detections=%u, Misses=%u\n", 
           IR_GetDetectionCount(IR_SENSOR_LEFT), IR_GetMissCount(IR_SENSOR_LEFT));
    printf("  Right: Detections=%u, Misses=%u\n", 
           IR_GetDetectionCount(IR_SENSOR_RIGHT), IR_GetMissCount(IR_SENSOR_RIGHT));
    
    // SD卡状态
    printf("\nSD Card Status:\n");
    printf("  Ready:         %s\n", SD_IsReady() ? "YES" : "NO");
    printf("  Pending Records: %u\n", SD_GetPendingRecordCount());
    printf("  Last Error:    %s\n", SD_GetLastError()[0] ? SD_GetLastError() : "None");
    
    // 记录数量
    printf("\nRecord Status:\n");
    printf("  Total Records: %u\n", Seeder_GetRecordCount());
    
    printf("====================================\n\n");
}

// 第二个核心运行的函数 - 用于处理传感器和电机控制
static void core1_main(void) {
    while (true) {
        // 更新红外传感器
        IR_Update();
        
        // 检查超时后的漏播处理
        if (IR_IsDetectionTimeout()) {
            bool left_detected = (IR_GetState(IR_SENSOR_LEFT) == IR_SENSOR_DETECTED);
            bool right_detected = (IR_GetState(IR_SENSOR_RIGHT) == IR_SENSOR_DETECTED);
            
            if (!left_detected && !right_detected) {
                // 两个传感器都未检测到，视为漏播
                Seeder_HandleSeedDetection(false);
            }
            
            IR_ResetDetection();
        }
        
        // 定期刷新SD卡缓冲（每5秒）
        if (absolute_time_diff_us(last_sd_flush_time, get_absolute_time()) >= 5000000) {
            if (SD_GetPendingRecordCount() > 0) {
                SD_FlushRecords();
            }
            last_sd_flush_time = get_absolute_time();
        }
        
        sleep_ms(1);
    }
}

int main(void) {
    // 初始化标准I/O
    stdio_init_all();
    
    // 初始化状态LED
    gpio_init(STATUS_LED_PIN);
    gpio_set_dir(STATUS_LED_PIN, GPIO_OUT);
    gpio_put(STATUS_LED_PIN, 0);
    
    // 等待串口连接
    sleep_ms(1000);
    
    printf("\n");
    printf("========================================\n");
    printf("  Pico Automatic Seeder Controller\n");
    printf("  Version: 2.1.0 (Enhanced Navigation)\n");
    printf("========================================\n\n");
    
    // 初始化配置
    printf("[INIT] Initializing configuration...\n");
    Config_Init();
    printf("[INIT] Configuration initialized\n");
    printf("[INIT]   Row spacing:   %.1f cm\n", seeder_config.row_spacing);
    printf("[INIT]   Plant spacing: %.1f cm\n", seeder_config.plant_spacing);
    printf("[INIT]   Row length:    %.1f m\n", seeder_config.row_length);
    
    // 初始化GPS模块
    printf("[INIT] Initializing GPS module...\n");
    GPS_Init();
    printf("[INIT] GPS module initialized\n");
    
    // 初始化编码器
    printf("[INIT] Initializing encoder...\n");
    Encoder_Init();
    printf("[INIT] Encoder initialized\n");
    printf("[INIT]   PPR:           %d\n", ENCODER_PPR);
    printf("[INIT]   Wheel diameter: %.1f cm\n", WHEEL_DIAMETER_CM);
    
    // 初始化步进电机
    printf("[INIT] Initializing stepper motors...\n");
    Stepper_Init();
    printf("[INIT] Stepper motors initialized\n");
    
    // 初始化红外传感器
    printf("[INIT] Initializing infrared sensors...\n");
    IR_Init();
    printf("[INIT] Infrared sensors initialized\n");
    
    // 初始化SD卡
    printf("[INIT] Initializing SD card...\n");
    SD_Init();
    if (SD_IsReady()) {
        printf("[INIT] SD card ready\n");
    } else {
        printf("[INIT] SD card not ready (will use buffer)\n");
    }
    
    // 初始化播种逻辑
    printf("[INIT] Initializing seeder logic...\n");
    Seeder_Init();
    printf("[INIT] Seeder logic initialized\n");
    
    // 注册回调函数
    Seeder_SetStateCallback(on_seeder_state_change);
    Seeder_SetSeedEventCallback(on_seed_event);
    Seeder_SetTurnCallback(on_turn_triggered);
    IR_SetDetectionCallback(on_ir_detection);
    
    // 初始化时间戳
    last_led_time = get_absolute_time();
    last_status_time = get_absolute_time();
    last_sd_flush_time = get_absolute_time();
    
    // 启动第二个核心
    printf("[INIT] Starting core 1 for sensor processing...\n");
    multicore_launch_core1(core1_main);
    printf("[INIT] Core 1 started\n");
    
    printf("\n[READY] System ready. Waiting for GPS fix...\n");
    printf("[INFO] Features enabled:\n");
    printf("[INFO]   - Encoder distance calibration\n");
    printf("[INFO]   - Immediate retry on first miss\n");
    printf("[INFO]   - Immediate replant with total sync\n");
    printf("[INFO]   - Row navigation with turn detection\n");
    printf("[INFO]   - CSV output with status markers for heatmap\n");
    printf("[INFO]   - Exponential sliding average distance fusion\n");
    printf("[INFO]   - Pending replant check in main loop\n");
    printf("[INFO]   - Same position record update instead of new record\n\n");
    
    // 主循环
    while (true) {
        // 更新播种逻辑 (处理GPS和播种计算)
        Seeder_Update();
        
        // ========== 新功能：补种标志检查 ==========
        // 检查是否有待处理的补种，一旦置位就立即触发
        if (Seeder_HasPendingReplant()) {
            printf("[REPLANT] Pending replant detected, triggering immediately...\n");
            
            // 立即调用补种函数
            Seeder_TriggerReplantImmediate();
            
            // 补种函数内部会清除标志
        }
        // ========== 补种标志检查结束 ==========
        
        // 更新状态LED
        update_status_led();
        
        // 输出系统状态
        print_system_status();
        
        sleep_ms(10);
    }
    
    return 0;
}
