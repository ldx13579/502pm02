#include "config.h"
#include <string.h>

// 全局配置变量定义
Seeder_Config_t seeder_config;
Seeder_Status_t seeder_status;
Encoder_Data_t encoder_data;
Navigation_Data_t navigation_data;
Fusion_Data_t fusion_data;
Ground_Wheel_Data_t ground_wheel_data;
PID_Controller_t pid_controller;
Line_Detection_Result_t line_detection_result;
Vision_State_t vision_state;
Steering_Actuator_t steering_actuator;

void Config_Init(void) {
    // 初始化播种配置为默认值
    seeder_config.row_spacing = DEFAULT_ROW_SPACING;
    seeder_config.plant_spacing = DEFAULT_PLANT_SPACING;
    seeder_config.row_length = ROW_LENGTH_METERS;
    seeder_config.steps_per_rev = STEPS_PER_REVOLUTION;
    seeder_config.microsteps = MICROSTEPS;
    
    // 初始化播种状态
    seeder_status.total_seeds = 0;
    seeder_status.missed_seeds = 0;
    seeder_status.replanted_seeds = 0;
    seeder_status.retry_attempts = 0;
    seeder_status.current_speed = 0.0f;
    seeder_status.start_lat = 0.0;
    seeder_status.start_lon = 0.0;
    seeder_status.current_row_start_lat = 0.0;
    seeder_status.current_row_start_lon = 0.0;
    seeder_status.operation_time = 0;
    
    // 初始化编码器数据
    memset(&encoder_data, 0, sizeof(Encoder_Data_t));
    
    // 初始化导航数据
    navigation_data.current_heading = 0.0f;
    navigation_data.target_heading = 0.0f;
    navigation_data.row_length_remaining = ROW_LENGTH_METERS;
    navigation_data.at_turn_point = false;
    navigation_data.turning = false;
    navigation_data.row_number = 1;
    navigation_data.next_row_start_lat = 0.0;
    navigation_data.next_row_start_lon = 0.0;
    navigation_data.row_end_lat = 0.0;
    navigation_data.row_end_lon = 0.0;
    navigation_data.vision_correction = 0.0f;
    navigation_data.vision_active = false;
    
    // 初始化融合数据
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
    
    // 初始化地轮测速数据
    memset(&ground_wheel_data, 0, sizeof(Ground_Wheel_Data_t));
    ground_wheel_data.valid = false;
    
    // 初始化PID控制器
    pid_controller.kp = PID_KP_DEFAULT;
    pid_controller.ki = PID_KI_DEFAULT;
    pid_controller.kd = PID_KD_DEFAULT;
    pid_controller.setpoint = TARGET_DEVIATION_CM;
    pid_controller.input = 0.0f;
    pid_controller.output = 0.0f;
    pid_controller.integral = 0.0f;
    pid_controller.last_error = 0.0f;
    pid_controller.derivative = 0.0f;
    pid_controller.output_max = PID_OUTPUT_MAX;
    pid_controller.output_min = PID_OUTPUT_MIN;
    pid_controller.integral_max = PID_INTEGRAL_MAX;
    pid_controller.dead_zone = PID_DEAD_ZONE;
    pid_controller.last_update_time = 0;
    
    // 初始化行线检测结果
    line_detection_result.deviation_cm = 0.0f;
    line_detection_result.confidence = 0.0f;
    line_detection_result.detected = false;
    line_detection_result.line_position = IMAGE_WIDTH / 2;
    line_detection_result.angle = 0.0f;
    
    // 初始化视觉状态
    vision_state = VISION_STATE_IDLE;
}

void Config_SetRowSpacing(float spacing) {
    if (spacing > 0.0f) {
        seeder_config.row_spacing = spacing;
    }
}

void Config_SetPlantSpacing(float spacing) {
    if (spacing > 0.0f) {
        seeder_config.plant_spacing = spacing;
    }
}

void Config_SetRowLength(float length) {
    if (length > 0.0f) {
        seeder_config.row_length = length;
    }
}

void Config_ResetToDefaults(void) {
    Config_Init();
}

const char* Config_GetSeedStatusString(Seed_Status_t status) {
    switch (status) {
        case SEED_STATUS_NORMAL:
            return "NORMAL";
        case SEED_STATUS_MISSED:
            return "MISSED";
        case SEED_STATUS_REPLANTED:
            return "REPLANTED";
        case SEED_STATUS_RETRY_FAILED:
            return "RETRY_FAILED";
        case SEED_STATUS_TURN_POINT:
            return "TURN_POINT";
        default:
            return "UNKNOWN";
    }
}
