#include "config.h"

// 全局配置变量定义
Seeder_Config_t seeder_config;
Seeder_Status_t seeder_status;

void Config_Init(void) {
    // 初始化播种配置为默认值
    seeder_config.row_spacing = DEFAULT_ROW_SPACING;
    seeder_config.plant_spacing = DEFAULT_PLANT_SPACING;
    seeder_config.steps_per_rev = STEPS_PER_REVOLUTION;
    seeder_config.microsteps = MICROSTEPS;
    
    // 初始化播种状态
    seeder_status.total_seeds = 0;
    seeder_status.missed_seeds = 0;
    seeder_status.replanted_seeds = 0;
    seeder_status.current_speed = 0.0f;
    seeder_status.start_lat = 0.0;
    seeder_status.start_lon = 0.0;
    seeder_status.operation_time = 0;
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

void Config_ResetToDefaults(void) {
    Config_Init();
}
