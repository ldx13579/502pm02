#ifndef NMEA_PARSER_H
#define NMEA_PARSER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// NMEA语句类型定义
typedef enum {
    NMEA_UNKNOWN,
    NMEA_GPRMC,    // 推荐最小定位信息
    NMEA_GNRMC,    // 北斗/GPS混合定位信息
    NMEA_GPGGA,    // 定位信息
    NMEA_GNGGA,    // 北斗/GPS混合定位信息
    NMEA_GPGSV,    // 卫星信息
    NMEA_GNGSV     // 北斗/GPS混合卫星信息
} NMEA_SentenceType_t;

// GPS解析状态
typedef enum {
    GPS_STATE_IDLE,
    GPS_STATE_SYNCING,
    GPS_STATE_RECEIVING,
    GPS_STATE_VALID
} GPS_State_t;

// 函数声明
void GPS_Init(void);
void GPS_Update(void);
bool GPS_GetData(GPS_Data_t *data);
void GPS_ClearBuffer(void);

// 内部辅助函数（用于测试）
NMEA_SentenceType_t GPS_IdentifySentence(const char *sentence);
bool GPS_ParseGPRMC(const char *sentence, GPS_Data_t *data);
bool GPS_ParseGPGGA(const char *sentence, GPS_Data_t *data);
double GPS_ConvertToDecimalDegrees(double nmea_coord, char direction);

#endif // NMEA_PARSER_H
