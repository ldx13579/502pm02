#ifndef OV7670_H
#define OV7670_H

#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

// OV7670 I2C地址
#define OV7670_I2C_ADDR 0x21

// OV7670传感器寄存器地址
#define OV7670_REG_GAIN          0x00
#define OV7670_REG_BLUE          0x01
#define OV7670_REG_RED           0x02
#define OV7670_REG_VREF          0x03
#define OV7670_REG_COM1          0x04
#define OV7670_REG_BAVE          0x05
#define OV7670_REG_GEAVE         0x06
#define OV7670_REG_COM2          0x09
#define OV7670_REG_PID           0x0A
#define OV7670_REG_VER           0x0B
#define OV7670_REG_COM3          0x0C
#define OV7670_REG_COM4          0x0D
#define OV7670_REG_COM5          0x0E
#define OV7670_REG_COM6          0x0F
#define OV7670_REG_AECH          0x10
#define OV7670_REG_CLKRC         0x11
#define OV7670_REG_COM7          0x12
#define OV7670_REG_COM8          0x13
#define OV7670_REG_COM9          0x14
#define OV7670_REG_COM10         0x15
#define OV7670_REG_RSVD          0x16
#define OV7670_REG_HSTART        0x17
#define OV7670_REG_HSTOP         0x18
#define OV7670_REG_VSTART        0x19
#define OV7670_REG_VSTOP         0x1A
#define OV7670_REG_PSHFT         0x1B
#define OV7670_REG_MIDH          0x1C
#define OV7670_REG_MIDL          0x1D
#define OV7670_REG_MVFP          0x1E
#define OV7670_REG_LAEC          0x1F
#define OV7670_REG_ADCCTR0       0x20
#define OV7670_REG_ADCCTR1       0x21
#define OV7670_REG_ADCCTR2       0x22
#define OV7670_REG_ADCCTR3       0x23
#define OV7670_REG_AEW           0x24
#define OV7670_REG_AEB           0x25
#define OV7670_REG_VPT           0x26
#define OV7670_REG_BBIAS         0x27
#define OV7670_REG_GBBIAS        0x28
#define OV7670_REG_RSVD2         0x29
#define OV7670_REG_EXHCH         0x2A
#define OV7670_REG_EXHCL         0x2B
#define OV7670_REG_RSVD3         0x2C
#define OV7670_REG_RSVD4         0x2D
#define OV7670_REG_ADVFL         0x2E
#define OV7670_REG_ADVFH         0x2F
#define OV7670_REG_YAVE          0x30
#define OV7670_REG_HSYST         0x31
#define OV7670_REG_HSYEN         0x32
#define OV7670_REG_HREF          0x33
#define OV7670_REG_CHLF          0x34
#define OV7670_REG_ARBLM         0x35
#define OV7670_REG_RSVD5         0x36
#define OV7670_REG_RSVD6         0x37
#define OV7670_REG_RSVD7         0x38
#define OV7670_REG_RSVD8         0x39
#define OV7670_REG_TSLB          0x3A
#define OV7670_REG_COM11         0x3B
#define OV7670_REG_COM12         0x3C
#define OV7670_REG_COM13         0x3D
#define OV7670_REG_COM14         0x3E
#define OV7670_REG_EDGE          0x3F
#define OV7670_REG_COM15         0x40
#define OV7670_REG_COM16         0x41
#define OV7670_REG_COM17         0x42
#define OV7670_REG_MTX1          0x4F
#define OV7670_REG_MTX2          0x50
#define OV7670_REG_MTX3          0x51
#define OV7670_REG_MTX4          0x52
#define OV7670_REG_MTX5          0x53
#define OV7670_REG_MTX6          0x54
#define OV7670_REG_MTX7          0x55
#define OV7670_REG_MTX8          0x56
#define OV7670_REG_MTX9          0x57
#define OV7670_REG_MTXS          0x58
#define OV7670_REG_CONTRAST      0x56
#define OV7670_REG_BRIGHTNESS    0x55
#define OV7670_REG_REG74         0x74
#define OV7670_REG_REG75         0x75
#define OV7670_REG_REG76         0x76

// COM7寄存器位定义
#define OV7670_COM7_RESET        0x80
#define OV7670_COM7_QCIF         0x10
#define OV7670_COM7_RGB          0x04

// COM15寄存器位定义
#define OV7670_COM15_RGB565      0x10

// 图像格式
typedef enum {
    OV7670_FORMAT_RGB565,
    OV7670_FORMAT_YUV422,
    OV7670_FORMAT_BAYER
} OV7670_Format_t;

// 图像分辨率
typedef enum {
    OV7670_RES_QVGA,    // 320x240
    OV7670_RES_QCIF,    // 176x144
    OV7670_RES_VGA      // 640x480
} OV7670_Resolution_t;

// OV7670状态
typedef enum {
    OV7670_STATE_IDLE,
    OV7670_STATE_INITIALIZING,
    OV7670_STATE_READY,
    OV7670_STATE_CAPTURING,
    OV7670_STATE_ERROR
} OV7670_State_t;

// 函数声明
void OV7670_Init(void);
void OV7670_DeInit(void);

// I2C读写函数
bool OV7670_WriteReg(uint8_t reg, uint8_t value);
uint8_t OV7670_ReadReg(uint8_t reg);
bool OV7670_WriteRegList(const uint8_t *reg_table, uint8_t count);

// 传感器配置
bool OV7670_Reset(void);
bool OV7670_SetFormat(OV7670_Format_t format);
bool OV7670_SetResolution(OV7670_Resolution_t resolution);
bool OV7670_SetBrightness(int8_t level);
bool OV7670_SetContrast(uint8_t level);
bool OV7670_SetHue(int8_t level);
bool OV7670_EnableAutoExposure(bool enable);
bool OV7670_EnableAutoWhiteBalance(bool enable);
bool OV7670_SetMirror(bool enable);
bool OV7670_SetFlip(bool enable);

// 图像采集
bool OV7670_StartCapture(void);
bool OV7670_StopCapture(void);
bool OV7670_IsFrameReady(void);
uint8_t* OV7670_GetFrameBuffer(void);
uint16_t OV7670_GetFrameWidth(void);
uint16_t OV7670_GetFrameHeight(void);

// 简化版采集（用于行线检测的灰度图像）
bool OV7670_CaptureGrayscale(uint8_t *buffer, uint16_t width, uint16_t height);
bool OV7670_CaptureROI(uint8_t *buffer, uint16_t x, uint16_t y, 
                        uint16_t width, uint16_t height);

// 状态获取
OV7670_State_t OV7670_GetState(void);
const char* OV7670_GetLastError(void);
uint16_t OV7670_GetProductID(void);
uint16_t OV7670_GetManufacturerID(void);

// DVP接口相关（并行数据）
void OV7670_DVP_Init(void);
void OV7670_DVP_EnableVSYNC_IRQ(bool enable);
void OV7670_DVP_EnableHREF_IRQ(bool enable);

// 用于测试的模拟模式
void OV7670_EnableSimulation(bool enable);
bool OV7670_IsSimulationEnabled(void);
void OV7670_SetSimulationDeviation(float deviation_cm);

#endif // OV7670_H
