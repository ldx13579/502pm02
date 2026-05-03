#include "nmea_parser.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"

// GPS缓冲区大小
#define GPS_BUFFER_SIZE 256
#define NMEA_MAX_SENTENCE_LENGTH 82

// 静态变量
static char gps_buffer[GPS_BUFFER_SIZE];
static uint16_t buffer_index = 0;
static GPS_Data_t current_gps_data;
static GPS_State_t gps_state = GPS_STATE_IDLE;
static bool data_updated = false;
static absolute_time_t last_gps_time;

void GPS_Init(void) {
    // 初始化UART
    uart_init(GPS_UART_ID, GPS_BAUD_RATE);
    gpio_set_function(GPS_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(GPS_RX_PIN, GPIO_FUNC_UART);
    
    // 设置UART参数
    uart_set_format(GPS_UART_ID, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(GPS_UART_ID, true);
    
    // 初始化GPS数据
    memset(&current_gps_data, 0, sizeof(GPS_Data_t));
    current_gps_data.valid = false;
    buffer_index = 0;
    gps_state = GPS_STATE_IDLE;
    data_updated = false;
    last_gps_time = get_absolute_time();
}

void GPS_Update(void) {
    // 从UART读取数据
    while (uart_is_readable(GPS_UART_ID)) {
        char c = uart_getc(GPS_UART_ID);
        
        // NMEA语句以$开头，以\r\n结尾
        if (c == '$') {
            // 开始新的语句
            buffer_index = 0;
            gps_buffer[buffer_index++] = c;
            gps_state = GPS_STATE_RECEIVING;
        } else if (gps_state == GPS_STATE_RECEIVING) {
            if (c == '\r' || c == '\n') {
                // 语句结束
                if (buffer_index > 0) {
                    gps_buffer[buffer_index] = '\0';
                    
                    // 解析语句
                    NMEA_SentenceType_t type = GPS_IdentifySentence(gps_buffer);
                    
                    if (type == NMEA_GPRMC || type == NMEA_GNRMC) {
                        if (GPS_ParseGPRMC(gps_buffer, &current_gps_data)) {
                            current_gps_data.timestamp = to_ms_since_boot(get_absolute_time());
                            current_gps_data.valid = true;
                            data_updated = true;
                            gps_state = GPS_STATE_VALID;
                        }
                    } else if (type == NMEA_GPGGA || type == NMEA_GNGGA) {
                        GPS_ParseGPGGA(gps_buffer, &current_gps_data);
                    }
                }
                buffer_index = 0;
                gps_state = GPS_STATE_IDLE;
            } else if (buffer_index < GPS_BUFFER_SIZE - 1) {
                gps_buffer[buffer_index++] = c;
            } else {
                // 缓冲区溢出，重置
                buffer_index = 0;
                gps_state = GPS_STATE_IDLE;
            }
        }
    }
}

bool GPS_GetData(GPS_Data_t *data) {
    if (data == NULL) {
        return false;
    }
    
    if (current_gps_data.valid) {
        *data = current_gps_data;
        data_updated = false;
        return true;
    }
    
    return false;
}

void GPS_ClearBuffer(void) {
    buffer_index = 0;
    gps_state = GPS_STATE_IDLE;
    memset(gps_buffer, 0, GPS_BUFFER_SIZE);
}

NMEA_SentenceType_t GPS_IdentifySentence(const char *sentence) {
    if (sentence == NULL || sentence[0] != '$') {
        return NMEA_UNKNOWN;
    }
    
    // 检查GPRMC
    if (strncmp(&sentence[1], "GPRMC", 5) == 0) {
        return NMEA_GPRMC;
    }
    // 检查GNRMC (北斗/GPS混合)
    if (strncmp(&sentence[1], "GNRMC", 5) == 0) {
        return NMEA_GNRMC;
    }
    // 检查GPGGA
    if (strncmp(&sentence[1], "GPGGA", 5) == 0) {
        return NMEA_GPGGA;
    }
    // 检查GNGGA (北斗/GPS混合)
    if (strncmp(&sentence[1], "GNGGA", 5) == 0) {
        return NMEA_GNGGA;
    }
    // 检查GPGSV
    if (strncmp(&sentence[1], "GPGSV", 5) == 0) {
        return NMEA_GPGSV;
    }
    // 检查GNGSV
    if (strncmp(&sentence[1], "GNGSV", 5) == 0) {
        return NMEA_GNGSV;
    }
    
    return NMEA_UNKNOWN;
}

bool GPS_ParseGPRMC(const char *sentence, GPS_Data_t *data) {
    if (sentence == NULL || data == NULL) {
        return false;
    }
    
    // GPRMC格式: $GPRMC,hhmmss.ss,A,llll.ll,a,yyyyy.yy,a,x.x,x.x,ddmmyy,x.x,a*hh
    // 字段: 0=ID, 1=UTC时间, 2=状态(A=有效), 3=纬度, 4=N/S, 5=经度, 6=E/W,
    //       7=地面速率(节), 8=地面航向(度), 9=日期, 10=磁偏角, 11=磁偏角方向, 12=校验和
    
    char fields[15][32];
    int field_count = 0;
    const char *ptr = sentence;
    const char *field_start = ptr;
    
    // 分割字段
    while (*ptr != '\0' && *ptr != '*' && field_count < 15) {
        if (*ptr == ',') {
            int len = ptr - field_start;
            if (len > 0 && len < 32) {
                strncpy(fields[field_count], field_start + 1, len - 1);
                fields[field_count][len - 1] = '\0';
            } else {
                fields[field_count][0] = '\0';
            }
            field_count++;
            field_start = ptr;
        }
        ptr++;
    }
    
    // 处理最后一个字段
    if (field_count < 15) {
        int len = ptr - field_start;
        if (len > 0 && len < 32) {
            strncpy(fields[field_count], field_start + 1, len - 1);
            fields[field_count][len - 1] = '\0';
        }
        field_count++;
    }
    
    // 检查字段数量
    if (field_count < 7) {
        return false;
    }
    
    // 检查定位状态 (A=有效)
    if (fields[2][0] != 'A') {
        data->valid = false;
        return false;
    }
    
    // 解析纬度
    if (strlen(fields[3]) > 0) {
        double lat = atof(fields[3]);
        char lat_dir = fields[4][0];
        data->latitude = GPS_ConvertToDecimalDegrees(lat, lat_dir);
    }
    
    // 解析经度
    if (strlen(fields[5]) > 0) {
        double lon = atof(fields[5]);
        char lon_dir = fields[6][0];
        data->longitude = GPS_ConvertToDecimalDegrees(lon, lon_dir);
    }
    
    // 解析速度 (节 -> km/h)
    if (strlen(fields[7]) > 0) {
        double speed_knots = atof(fields[7]);
        data->speed = (float)(speed_knots * 1.852);
    }
    
    // 解析航向 (度) - 字段8
    if (field_count > 8 && strlen(fields[8]) > 0) {
        data->heading = (float)atof(fields[8]);
    } else {
        data->heading = 0.0f;
    }
    
    return true;
}

bool GPS_ParseGPGGA(const char *sentence, GPS_Data_t *data) {
    if (sentence == NULL || data == NULL) {
        return false;
    }
    
    // GPGGA格式: $GPGGA,hhmmss.ss,llll.ll,a,yyyyy.yy,a,x,xx,x.x,x.x,M,x.x,M,x.x,xxxx*hh
    // 字段: 0=ID, 1=UTC时间, 2=纬度, 3=N/S, 4=经度, 5=E/W, 6=定位质量,
    //       7=卫星数, 8=水平精度因子, 9=海拔高度, 10=M, 11=大地水准面高度, 12=M,
    //       13=差分GPS数据龄期, 14=差分站ID, 15=校验和
    
    char fields[20][32];
    int field_count = 0;
    const char *ptr = sentence;
    const char *field_start = ptr;
    
    // 分割字段
    while (*ptr != '\0' && *ptr != '*' && field_count < 20) {
        if (*ptr == ',') {
            int len = ptr - field_start;
            if (len > 0 && len < 32) {
                strncpy(fields[field_count], field_start + 1, len - 1);
                fields[field_count][len - 1] = '\0';
            } else {
                fields[field_count][0] = '\0';
            }
            field_count++;
            field_start = ptr;
        }
        ptr++;
    }
    
    // 检查字段数量
    if (field_count < 8) {
        return false;
    }
    
    // 解析卫星数量
    if (strlen(fields[7]) > 0) {
        data->satellites = (uint8_t)atoi(fields[7]);
    }
    
    // 解析海拔高度
    if (strlen(fields[9]) > 0) {
        data->altitude = (float)atof(fields[9]);
    }
    
    return true;
}

double GPS_ConvertToDecimalDegrees(double nmea_coord, char direction) {
    // NMEA格式: 纬度 dddmm.mmmm, 经度 dddmm.mmmm
    // 转换为十进制度: 度 + 分/60
    
    if (nmea_coord == 0.0) {
        return 0.0;
    }
    
    // 提取度数部分
    double degrees = floor(nmea_coord / 100.0);
    
    // 提取分数部分
    double minutes = nmea_coord - (degrees * 100.0);
    
    // 转换为十进制度
    double decimal = degrees + (minutes / 60.0);
    
    // 根据方向调整符号
    if (direction == 'S' || direction == 'W') {
        decimal = -decimal;
    }
    
    return decimal;
}
