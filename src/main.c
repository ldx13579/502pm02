#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "config.h"
#include "nmea_parser.h"
#include "stepper.h"
#include "encoder.h"
#include "ground_wheel.h"
#include "seeder_logic.h"
#include "infrared.h"
#include "sd_card.h"
#include "pid_controller.h"
#include "steering_actuator.h"
#include "ov7670.h"
#include "line_detection.h"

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
    
    // 地轮测速状态
    printf("\nGround Wheel Status:\n");
    printf("  Pulse Count:  %ld\n", Ground_Wheel_GetPulseCount());
    printf("  Distance:     %.2f m\n", Ground_Wheel_GetDistanceCM() / 100.0f);
    printf("  Raw Speed:    %.2f km/h\n", Ground_Wheel_GetRawSpeedKMH());
    printf("  Filtered Speed: %.2f km/h\n", Ground_Wheel_GetSpeedKMH());
    printf("  Calibration:  %.3f\n", Ground_Wheel_GetCalibrationFactor());
    printf("  PPR:          %d\n", GROUND_WHEEL_ENCODER_PPR);
    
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
    
    // 视觉行线检测状态
    printf("\nVision Line Detection Status:\n");
    printf("  Line Detected: %s\n", Line_Detection_IsLineDetected() ? "YES" : "NO");
    printf("  Deviation:     %.2f cm\n", Line_Detection_GetDeviation());
    printf("  Confidence:    %.2f\n", Line_Detection_GetConfidence());
    printf("  Simulation:    %s\n", Line_Detection_IsSimulationEnabled() ? "Enabled" : "Disabled");
    printf("  Threshold:     %d\n", Line_Detection_GetThreshold());
    
    // PID控制器状态
    printf("\nPID Controller Status:\n");
    float kp, ki, kd;
    PID_GetTunings(&kp, &ki, &kd);
    printf("  Kp:            %.3f\n", kp);
    printf("  Ki:            %.3f\n", ki);
    printf("  Kd:            %.3f\n", kd);
    printf("  Setpoint:      %.1f cm\n", PID_GetSetpoint());
    printf("  Error:         %.2f cm\n", PID_GetError());
    printf("  Integral:      %.2f\n", PID_GetIntegral());
    printf("  Derivative:    %.2f\n", PID_GetDerivative());
    printf("  Output:        %.2f\n", PID_GetOutput());
    printf("  Last Correction: %.2f deg\n", PID_GetLastCorrection());
    printf("  In Dead Zone:  %s\n", PID_IsInDeadZone() ? "YES" : "NO");
    
    // 视觉纠偏目标
    printf("\nTarget Deviation (for 1cm accuracy):\n");
    printf("  Target:       ±%.1f cm\n", TARGET_ACCURACY_CM);
    printf("  Max allowed:  ±%.1f cm\n", MAX_DEVIATION_CM);
    printf("  Current:      %s\n", 
           fabs(Line_Detection_GetDeviation()) <= TARGET_ACCURACY_CM ? "WITHIN TARGET" : "OUT OF TARGET");
    
    // 转向执行器状态
    printf("\nSteering Actuator Status:\n");
    printf("  Target Angle:  %.2f deg\n", Steering_GetTargetAngle());
    printf("  Current Angle: %.2f deg\n", Steering_GetCurrentAngle());
    printf("  Current Pulse: %d us\n", Steering_GetPulseWidth());
    printf("  Mode:          %s\n", 
           Steering_GetMode() == STEERING_MODE_SMOOTH ? "Smooth" : "Direct");
    printf("  Moving:        %s\n", Steering_IsMoving() ? "YES" : "NO");
    printf("  Enabled:       %s\n", Steering_IsEnabled() ? "YES" : "NO");
    printf("  Smooth Rate:   %.2f\n", Steering_GetSmoothRate());
    printf("  Dead Zone:     %.2f deg\n", Steering_GetDeadZone());
    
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
        // 更新地轮测速（高优先级，需要高频更新）
        Ground_Wheel_Update();
        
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
    printf("  Version: 3.0.0 (Vision + Ground Wheel)\n");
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
    
    // 初始化地轮测速
    printf("[INIT] Initializing ground wheel encoder...\n");
    Ground_Wheel_Init();
    printf("[INIT] Ground wheel encoder initialized\n");
    printf("[INIT]   PPR:           %d\n", GROUND_WHEEL_ENCODER_PPR);
    printf("[INIT]   Wheel diameter: %.1f cm\n", GROUND_WHEEL_DIAMETER_CM);
    printf("[INIT]   Filter alpha:  %.2f\n", SPEED_FILTER_ALPHA);
    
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
    
    // 初始化转向执行器
    printf("[INIT] Initializing steering actuator...\n");
    Steering_Init();
    printf("[INIT] Steering actuator initialized\n");
    printf("[INIT]   PWM pin:       %d\n", STEERING_PWM_PIN);
    printf("[INIT]   Center:        %d us\n", STEERING_CENTER_US);
    printf("[INIT]   Range:         %.1f to %.1f deg\n", STEERING_MIN_ANGLE, STEERING_MAX_ANGLE);
    printf("[INIT]   Smooth rate:   %.2f\n", STEERING_SMOOTH_RATE);
    
    // 初始化PID控制器
    printf("[INIT] Initializing PID controller...\n");
    PID_Init();
    printf("[INIT] PID controller initialized\n");
    printf("[INIT]   Kp:            %.3f\n", PID_KP_DEFAULT);
    printf("[INIT]   Ki:            %.3f\n", PID_KI_DEFAULT);
    printf("[INIT]   Kd:            %.3f\n", PID_KD_DEFAULT);
    printf("[INIT]   Target:        %.1f cm\n", TARGET_DEVIATION_CM);
    printf("[INIT]   Dead zone:     %.1f cm\n", PID_DEAD_ZONE);
    printf("[INIT]   Auto-tune:     Uses actual Tu measurement\n");
    
    // 初始化OV7670摄像头
    printf("[INIT] Initializing OV7670 camera...\n");
    OV7670_Init();
    printf("[INIT] OV7670 camera initialized\n");
    printf("[INIT]   I2C addr:      0x%02X\n", OV7670_I2C_ADDR);
    printf("[INIT]   Resolution:    %dx%d\n", OV7670_GetFrameWidth(), OV7670_GetFrameHeight());
    printf("[INIT]   Simulation:    %s\n", OV7670_IsSimulationEnabled() ? "Enabled" : "Disabled");
    
    // 初始化视觉行线检测
    printf("[INIT] Initializing line detection...\n");
    Line_Detection_Init();
    printf("[INIT] Line detection initialized\n");
    printf("[INIT]   Image size:    %dx%d\n", IMAGE_WIDTH, IMAGE_HEIGHT);
    printf("[INIT]   ROI:           y=%d, height=%d\n", IMAGE_ROI_Y_START, IMAGE_ROI_Y_HEIGHT);
    printf("[INIT]   Threshold:     %d\n", IMAGE_BINARY_THRESHOLD);
    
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
    printf("[INFO]   - Same position record update instead of new record\n");
    printf("[INFO]   - Ground wheel speed sensor (replaces GPS speed)\n");
    printf("[INFO]   - PID controller with actual Tu measurement auto-tune\n");
    printf("[INFO]   - Vision correction closed-loop: OV7670 -> Detection -> PID -> Steering\n");
    printf("[INFO]   - Target accuracy: ±1cm (from ±5cm)\n\n");
    
    // 主循环
    while (true) {
        // 更新播种逻辑 (处理GPS和播种计算)
        Seeder_Update();
        
        // 更新转向执行器 (平滑过渡)
        Steering_Update();
        
        // ========== 视觉行线纠偏闭环控制 ==========
        // 只有在播种状态下才进行视觉纠偏
        if (Seeder_GetState() == SEEDER_STATE_SEEDING) {
            
            // 1. 图像采集 (从OV7670采集灰度图像)
            static uint8_t image_buffer[IMAGE_BUFFER_SIZE];
            bool capture_success = OV7670_CaptureGrayscale(
                image_buffer, IMAGE_WIDTH, IMAGE_HEIGHT
            );
            
            if (capture_success) {
                // 2. 行线检测处理
                // 使用采集到的图像进行处理
                Line_Detection_Run(image_buffer);
                
                // 3. 获取检测结果
                if (Line_Detection_IsLineDetected()) {
                    float deviation = Line_Detection_GetDeviation();
                    float confidence = Line_Detection_GetConfidence();
                    
                    // 只有置信度足够时才进行纠偏
                    if (confidence > 0.5f) {
                        // 4. PID计算
                        // 计算时间差用于带时间补偿的PID计算
                        float correction = PID_ComputeLineCorrection(deviation);
                        
                        // 5. 写入转向执行器的目标角度寄存器
                        // PID输出直接作为转向目标角度
                        Steering_SetTargetAngle(correction);
                        
                        // 输出纠偏信息 (每500ms输出一次)
                        static absolute_time_t last_correction_time = {0};
                        if (absolute_time_diff_us(last_correction_time, get_absolute_time()) >= 500000) {
                            printf("[VISION_CLOSED_LOOP] Deviation: %.2f cm, Confidence: %.2f\n", 
                                   deviation, confidence);
                            printf("[VISION_CLOSED_LOOP] PID Correction: %.2f deg -> Steering Target\n", 
                                   correction);
                            printf("[VISION_CLOSED_LOOP] Current Steering: %.2f deg\n",
                                   Steering_GetCurrentAngle());
                            last_correction_time = get_absolute_time();
                        }
                        
                        // 更新导航数据
                        navigation_data.vision_correction = correction;
                        navigation_data.vision_active = true;
                    } else {
                        // 置信度低，保持当前角度
                        navigation_data.vision_active = false;
                    }
                } else {
                    // 未检测到行线，逐渐回正
                    static absolute_time_t last_no_detection = {0};
                    if (absolute_time_diff_us(last_no_detection, get_absolute_time()) >= 1000000) {
                        // 1秒未检测到行线，警告
                        printf("[VISION_WARNING] No line detected for 1 second, centering steering\n");
                        last_no_detection = get_absolute_time();
                    }
                    navigation_data.vision_active = false;
                }
            }
        } else {
            // 不在播种状态，回正转向
            if (Steering_GetCurrentAngle() != 0.0f) {
                Steering_Center();
            }
            navigation_data.vision_active = false;
        }
        // ========== 视觉行线纠偏闭环控制结束 ==========
        
        // ========== 补种标志检查 ==========
        // 检查是否有待处理的补种，一旦置位就立即触发
        if (Seeder_HasPendingReplant()) {
            printf("[REPLANT] Pending replant detected, triggering immediately...\n");
            
            // 立即调用补种函数
            Seeder_TriggerReplantImmediate();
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
