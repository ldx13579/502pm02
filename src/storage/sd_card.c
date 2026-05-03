#include "sd_card.h"
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"

// 最大缓冲记录数
#define MAX_PENDING_RECORDS 50
#define MAX_ERROR_MSG_LEN 128
#define CSV_LINE_BUFFER_SIZE 128

// 静态变量
static SD_State_t sd_state = SD_STATE_IDLE;
static char last_error[MAX_ERROR_MSG_LEN] = "";
static Seed_Record_Extended_t pending_records[MAX_PENDING_RECORDS];
static uint16_t pending_count = 0;

// 文件打开状态
static bool files_open[3] = {false, false, false};

// CSV表头 - 播种记录
#define SEED_RECORDS_HEADER "sequence_number,latitude,longitude,status,status_name,row_number,timestamp_ms,gps_accuracy_m\n"

// CSV表头 - 摘要
#define SUMMARY_HEADER "start_time_ms,total_seeds,missed_seeds,replanted_seeds,retry_attempts,row_spacing_cm,plant_spacing_cm,row_length_m,total_rows\n"

// CSV表头 - 转向节点
#define TURN_POINTS_HEADER "row_number,latitude,longitude,timestamp_ms\n"

void SD_Init(void) {
    sd_state = SD_STATE_INITIALIZING;
    
    // 初始化SPI
    spi_init(SD_SPI_ID, 1000 * 1000);  // 1MHz初始速度
    gpio_set_function(SD_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(SD_MOSI_PIN, GPIO_FUNC_SPI);
    gpio_set_function(SD_MISO_PIN, GPIO_FUNC_SPI);
    
    // CS引脚
    gpio_init(SD_CS_PIN);
    gpio_set_dir(SD_CS_PIN, GPIO_OUT);
    gpio_put(SD_CS_PIN, 1);  // 初始高电平
    
    // 清空错误
    SD_ClearError();
    
    // 清空缓冲
    pending_count = 0;
    memset(files_open, 0, sizeof(files_open));
    
    // 这里简化处理：标记为就绪
    // 实际应用中需要初始化SD卡并检测
    sd_state = SD_STATE_READY;
    
    // 注意：完整的SD卡初始化需要：
    // 1. 发送CMD0复位
    // 2. 发送CMD8检查电压范围
    // 3. 发送ACMD41获取操作条件
    // 4. 发送CMD16设置块大小
    // 这里简化为直接就绪状态
}

SD_State_t SD_GetState(void) {
    return sd_state;
}

bool SD_IsReady(void) {
    return sd_state == SD_STATE_READY;
}

bool SD_OpenFile(SD_FileType_t type) {
    if (!SD_IsReady()) {
        snprintf(last_error, MAX_ERROR_MSG_LEN, "SD card not ready");
        return false;
    }
    
    if (files_open[type]) {
        return true;  // 已经打开
    }
    
    // 实际应用中需要创建/打开文件
    // 这里简化处理
    files_open[type] = true;
    
    // 第一次打开时写入表头
    // 实际应用中需要检查文件是否存在
    
    return true;
}

bool SD_CloseFile(SD_FileType_t type) {
    if (!files_open[type]) {
        return true;
    }
    
    // 刷新缓冲区
    if (type == SD_FILE_SEED_RECORDS && pending_count > 0) {
        SD_FlushRecords();
    }
    
    // 实际应用中需要关闭文件
    files_open[type] = false;
    
    return true;
}

bool SD_SyncFiles(void) {
    // 刷新所有缓冲
    if (pending_count > 0) {
        SD_FlushRecords();
    }
    
    // 实际应用中需要同步文件系统
    return true;
}

void SD_FormatSeedRecordCSV(const Seed_Record_Extended_t *record, char *buffer, uint16_t buffer_size) {
    if (record == NULL || buffer == NULL || buffer_size < CSV_LINE_BUFFER_SIZE) {
        if (buffer != NULL && buffer_size > 0) {
            buffer[0] = '\0';
        }
        return;
    }
    
    // 获取状态名称
    const char *status_name = Config_GetSeedStatusString(record->status);
    
    // 格式: sequence_number,latitude,longitude,status,status_name,row_number,timestamp_ms,gps_accuracy_m
    snprintf(buffer, buffer_size,
             "%lu,%.8f,%.8f,%d,%s,%u,%lu,%.2f\n",
             record->sequence_number,
             record->latitude,
             record->longitude,
             (int)record->status,
             status_name,
             record->row_number,
             record->timestamp,
             record->gps_accuracy);
}

bool SD_WriteSeedRecord(const Seed_Record_Extended_t *record) {
    if (record == NULL) {
        snprintf(last_error, MAX_ERROR_MSG_LEN, "Null record pointer");
        return false;
    }
    
    if (!SD_IsReady()) {
        // SD卡不可用时，记录到缓冲区
        if (pending_count < MAX_PENDING_RECORDS) {
            pending_records[pending_count++] = *record;
            return true;
        } else {
            snprintf(last_error, MAX_ERROR_MSG_LEN, "Pending buffer full");
            return false;
        }
    }
    
    // 写入到缓冲
    if (pending_count < MAX_PENDING_RECORDS) {
        pending_records[pending_count++] = *record;
        
        // 达到一定数量时自动刷新
        if (pending_count >= MAX_PENDING_RECORDS - 5) {
            return SD_FlushRecords();
        }
        
        return true;
    } else {
        // 缓冲满，立即刷新
        if (!SD_FlushRecords()) {
            return false;
        }
        
        if (pending_count < MAX_PENDING_RECORDS) {
            pending_records[pending_count++] = *record;
            return true;
        }
        
        snprintf(last_error, MAX_ERROR_MSG_LEN, "Write failed after flush");
        return false;
    }
}

bool SD_WriteSeedRecordCSV(const Seed_Record_Extended_t *record) {
    if (!SD_IsReady()) {
        return SD_WriteSeedRecord(record);  // 使用缓冲
    }
    
    // 确保文件已打开
    if (!files_open[SD_FILE_SEED_RECORDS]) {
        if (!SD_OpenFile(SD_FILE_SEED_RECORDS)) {
            return false;
        }
    }
    
    char buffer[CSV_LINE_BUFFER_SIZE];
    SD_FormatSeedRecordCSV(record, buffer, CSV_LINE_BUFFER_SIZE);
    
    // 实际应用中需要写入文件
    // 这里输出到串口用于调试
    printf("[SD_CSV] %s", buffer);
    
    return true;
}

bool SD_WriteSummary(void) {
    if (!SD_IsReady()) {
        snprintf(last_error, MAX_ERROR_MSG_LEN, "SD card not ready for summary");
        return false;
    }
    
    // 确保文件已打开
    if (!files_open[SD_FILE_SUMMARY]) {
        if (!SD_OpenFile(SD_FILE_SUMMARY)) {
            return false;
        }
    }
    
    // 构建摘要信息
    char buffer[256];
    uint32_t timestamp = to_ms_since_boot(get_absolute_time());
    
    snprintf(buffer, sizeof(buffer),
             "%lu,%lu,%lu,%lu,%lu,%.1f,%.1f,%.1f,%u\n",
             timestamp,
             seeder_status.total_seeds,
             seeder_status.missed_seeds,
             seeder_status.replanted_seeds,
             seeder_status.retry_attempts,
             seeder_config.row_spacing,
             seeder_config.plant_spacing,
             seeder_config.row_length,
             navigation_data.row_number);
    
    // 实际应用中需要写入文件
    printf("[SD_SUMMARY] %s", buffer);
    
    return true;
}

bool SD_WriteTurnPoint(double lat, double lon, uint8_t row_number) {
    if (!SD_IsReady()) {
        snprintf(last_error, MAX_ERROR_MSG_LEN, "SD card not ready for turn point");
        return false;
    }
    
    // 确保文件已打开
    if (!files_open[SD_FILE_TURN_POINTS]) {
        if (!SD_OpenFile(SD_FILE_TURN_POINTS)) {
            return false;
        }
    }
    
    // 构建转向节点记录
    char buffer[128];
    uint32_t timestamp = to_ms_since_boot(get_absolute_time());
    
    snprintf(buffer, sizeof(buffer),
             "%u,%.8f,%.8f,%lu\n",
             row_number,
             lat,
             lon,
             timestamp);
    
    // 实际应用中需要写入文件
    printf("[SD_TURN] %s", buffer);
    
    return true;
}

bool SD_FlushRecords(void) {
    if (pending_count == 0) {
        return true;
    }
    
    if (!SD_IsReady()) {
        snprintf(last_error, MAX_ERROR_MSG_LEN, "Cannot flush: SD not ready");
        return false;
    }
    
    // 确保文件已打开
    if (!files_open[SD_FILE_SEED_RECORDS]) {
        if (!SD_OpenFile(SD_FILE_SEED_RECORDS)) {
            return false;
        }
    }
    
    // 写入所有缓冲记录
    bool success = true;
    for (uint16_t i = 0; i < pending_count; i++) {
        if (!SD_WriteSeedRecordCSV(&pending_records[i])) {
            success = false;
            // 继续尝试写入剩余记录
        }
    }
    
    // 清空缓冲
    pending_count = 0;
    
    return success;
}

uint16_t SD_GetPendingRecordCount(void) {
    return pending_count;
}

const char* SD_GetLastError(void) {
    return last_error;
}

void SD_ClearError(void) {
    last_error[0] = '\0';
}

// 辅助函数：生成完整的播种数据用于热图
// 这些记录包含足够的信息供外部工具渲染热图：
// - 经纬度坐标
// - 播种状态（0=正常, 1=漏播, 2=补种成功, 3=重试失败, 4=转向节点）
// - 状态名称（便于阅读）
// - 行号（用于分组）
// - 时间戳（用于排序）
// - GPS精度（用于质量过滤）

// 热图渲染工具可以：
// 1. 根据经纬度绘制点
// 2. 根据状态使用不同颜色：
//    - 绿色：正常播种
//    - 红色：漏播/重试失败
//    - 黄色：补种成功
//    - 蓝色：转向节点
// 3. 根据行号分组显示
// 4. 过滤掉GPS精度低的点
