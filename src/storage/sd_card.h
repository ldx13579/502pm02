#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// SD卡状态
typedef enum {
    SD_STATE_IDLE,
    SD_STATE_INITIALIZING,
    SD_STATE_READY,
    SD_STATE_ERROR,
    SD_STATE_WRITE_ERROR
} SD_State_t;

// 文件类型
typedef enum {
    SD_FILE_SEED_RECORDS,    // 播种记录
    SD_FILE_SUMMARY,         // 统计摘要
    SD_FILE_TURN_POINTS      // 转向节点
} SD_FileType_t;

// CSV文件格式
// 播种记录CSV格式:
// sequence_number,latitude,longitude,status,row_number,timestamp,gps_accuracy
// 
// 状态码说明:
// 0 - NORMAL (正常播种)
// 1 - MISSED (漏播)
// 2 - REPLANTED (补种成功)
// 3 - RETRY_FAILED (重试后失败)
// 4 - TURN_POINT (转向节点)

// 函数声明
void SD_Init(void);
SD_State_t SD_GetState(void);
bool SD_IsReady(void);

// 文件操作
bool SD_OpenFile(SD_FileType_t type);
bool SD_CloseFile(SD_FileType_t type);
bool SD_SyncFiles(void);

// 写入播种记录
bool SD_WriteSeedRecord(const Seed_Record_Extended_t *record);
bool SD_WriteSeedRecordCSV(const Seed_Record_Extended_t *record);

// 写入统计摘要
bool SD_WriteSummary(void);

// 写入转向节点
bool SD_WriteTurnPoint(double lat, double lon, uint8_t row_number);

// 批量写入记录
bool SD_FlushRecords(void);
uint16_t SD_GetPendingRecordCount(void);

// 错误处理
const char* SD_GetLastError(void);
void SD_ClearError(void);

// 辅助函数 - 生成格式化CSV行
void SD_FormatSeedRecordCSV(const Seed_Record_Extended_t *record, char *buffer, uint16_t buffer_size);

#endif // SD_CARD_H
