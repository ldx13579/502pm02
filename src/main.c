#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "config.h"
#include "nmea_parser.h"
#include "stepper.h"
#include "seeder_logic.h"
#include "infrared.h"

// 状态LED闪烁间隔
#define STATUS_LED_BLINK_INTERVAL 500

// 前一次LED状态时间
static absolute_time_t last_led_time;
static bool led_state = false;

// 前一次状态输出时间
static absolute_time_t last_status_time;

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
        case SEEDER_STATE_ERROR:
            state_str = "ERROR";
            break;
        default:
            state_str = "UNKNOWN";
            break;
    }
    
    printf("[STATE] Seeder state changed to: %s\n", state_str);
}

// 播种事件回调函数
static void on_seed_event(Seed_Event_t event, double lat, double lon) {
    const char *event_str;
    
    switch (event) {
        case SEED_EVENT_PLANT:
            event_str = "PLANT";
            break;
        case SEED_EVENT_MISS:
            event_str = "MISS";
            break;
        case SEED_EVENT_REPLANT:
            event_str = "REPLANT";
            break;
        default:
            event_str = "UNKNOWN";
            break;
    }
    
    printf("[EVENT] Seed event: %s at (%.6f, %.6f)\n", event_str, lat, lon);
}

// 红外传感器检测回调函数
static void on_ir_detection(IR_SensorPosition_t sensor, bool detected) {
    const char *sensor_str = (sensor == IR_SENSOR_LEFT) ? "LEFT" : "RIGHT";
    const char *status_str = detected ? "DETECTED" : "MISSED";
    
    printf("[IR] %s sensor: %s\n", sensor_str, status_str);
    
    // 通知播种逻辑模块
    if (Seeder_GetState() == SEEDER_STATE_SEEDING) {
        Seeder_HandleSeedDetection(detected);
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
        printf("  Altitude:  %.2f m\n", gps_data.altitude);
        printf("  Satellites: %u\n", gps_data.satellites);
    } else {
        printf("GPS Status: NO FIX\n");
    }
    
    printf("\nSeeder Status:\n");
    printf("  Total Seeds:   %u\n", Seeder_GetTotalSeeds());
    printf("  Missed Seeds:  %u\n", Seeder_GetMissedSeeds());
    printf("  Replanted:     %u\n", Seeder_GetReplantedSeeds());
    printf("  Current Speed: %.2f km/h\n", seeder_status.current_speed);
    
    printf("\nIR Sensors:\n");
    printf("  Left:  Detections=%u, Misses=%u\n", 
           IR_GetDetectionCount(IR_SENSOR_LEFT), IR_GetMissCount(IR_SENSOR_LEFT));
    printf("  Right: Detections=%u, Misses=%u\n", 
           IR_GetDetectionCount(IR_SENSOR_RIGHT), IR_GetMissCount(IR_SENSOR_RIGHT));
    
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
    printf("  Version: 1.0.0\n");
    printf("========================================\n\n");
    
    // 初始化配置
    printf("[INIT] Initializing configuration...\n");
    Config_Init();
    printf("[INIT] Configuration initialized\n");
    
    // 初始化GPS模块
    printf("[INIT] Initializing GPS module...\n");
    GPS_Init();
    printf("[INIT] GPS module initialized\n");
    
    // 初始化步进电机
    printf("[INIT] Initializing stepper motors...\n");
    Stepper_Init();
    printf("[INIT] Stepper motors initialized\n");
    
    // 初始化红外传感器
    printf("[INIT] Initializing infrared sensors...\n");
    IR_Init();
    printf("[INIT] Infrared sensors initialized\n");
    
    // 初始化播种逻辑
    printf("[INIT] Initializing seeder logic...\n");
    Seeder_Init();
    printf("[INIT] Seeder logic initialized\n");
    
    // 注册回调函数
    Seeder_SetStateCallback(on_seeder_state_change);
    Seeder_SetSeedEventCallback(on_seed_event);
    IR_SetDetectionCallback(on_ir_detection);
    
    // 初始化时间戳
    last_led_time = get_absolute_time();
    last_status_time = get_absolute_time();
    
    // 启动第二个核心
    printf("[INIT] Starting core 1 for sensor processing...\n");
    multicore_launch_core1(core1_main);
    printf("[INIT] Core 1 started\n");
    
    printf("\n[READY] System ready. Waiting for GPS fix...\n\n");
    
    // 主循环
    while (true) {
        // 更新播种逻辑 (处理GPS和播种计算)
        Seeder_Update();
        
        // 更新状态LED
        update_status_led();
        
        // 输出系统状态
        print_system_status();
        
        // 检查是否需要启动检测定时器
        Seeder_State_t state = Seeder_GetState();
        if (state == SEEDER_STATE_SEEDING) {
            // 每次播种后启动检测定时器
            // 这里简化处理，实际应在播种触发后启动
        }
        
        sleep_ms(10);
    }
    
    return 0;
}
