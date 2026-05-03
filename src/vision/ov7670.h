#ifndef OV7670_H
#define OV7670_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// OV7670 I2C地址
#define OV7670_I2C_ADDR     0x21    // 写地址
#define OV7670_I2C_ADDR_R   0x43    // 读地址

// OV7670寄存器定义
#define OV7670_REG_GAIN      0x00    // AGC增益
#define OV7670_REG_BLUE      0x01    // AWB蓝色增益
#define OV7670_REG_RED       0x02    // AWB红色增益
#define OV7670_REG_VREF      0x03    // 垂直参考
#define OV7670_REG_COM1      0x04    // 控制1
#define OV7670_REG_BAVE      0x05    // U平均
#define OV7670_REG_GEAVE     0x06    // Y平均
#define OV7670_REG_RAVE      0x07    // V平均
#define OV7670_REG_COM2      0x09    // 控制2
#define OV7670_REG_PID       0x0A    // 产品ID MSB
#define OV7670_REG_VER       0x0B    // 产品ID LSB
#define OV7670_REG_COM3      0x0C    // 控制3
#define OV7670_REG_COM4      0x0D    // 控制4
#define OV7670_REG_COM5      0x0E    // 控制5
#define OV7670_REG_COM6      0x0F    // 控制6
#define OV7670_REG_AECH      0x10    // 曝光增益 MSB
#define OV7670_REG_CLKRC     0x11    // 时钟控制
#define OV7670_REG_COM7      0x12    // 控制7 (重要)
#define OV7670_REG_COM8      0x13    // 控制8
#define OV7670_REG_COM9      0x14    // 控制9
#define OV7670_REG_COM10     0x15    // 控制10
#define OV7670_REG_HSTART    0x17    // H开始
#define OV7670_REG_HSTOP     0x18    // H结束
#define OV7670_REG_VSTART    0x19    // V开始
#define OV7670_REG_VSTOP     0x1A    // V结束
#define OV7670_REG_PSHFT     0x1B    // 像素移位
#define OV7670_REG_MIDH      0x1C    // 制造商ID高字节
#define OV7670_REG_MIDL      0x1D    // 制造商ID低字节
#define OV7670_REG_LAEC      0x1F    // 亮区AEC上限
#define OV7670_REG_COM11     0x20    // 控制11
#define OV7670_REG_GSP       0x22    // GAMMA曲线起始
#define OV7670_REG_GSP_END   0x2F    // GAMMA曲线结束
#define OV7670_REG_HAECH     0x31    // 直方图AEC高字节
#define OV7670_REG_COM12     0x3D    // 控制12
#define OV7670_REG_COM13     0x3E    // 控制13 (颜色矩阵)
#define OV7670_REG_COM14     0x3F    // 控制14
#define OV7670_REG_COM15     0x40    // 控制15 (数据范围)
#define OV7670_REG_COM16     0x41    // 控制16 (边缘增强)
#define OV7670_REG_COM17     0x42    // 控制17 (AWB范围)
#define OV7670_REG_AWBC1     0x43    // AWB控制1
#define OV7670_REG_AWBC2     0x44    // AWB控制2
#define OV7670_REG_AWBC3     0x45    // AWB控制3
#define OV7670_REG_AWBC4     0x46    // AWB控制4
#define OV7670_REG_AWBC5     0x47    // AWB控制5
#define OV7670_REG_AWBC6     0x48    // AWB控制6
#define OV7670_REG_AWBC7     0x49    // AWB控制7
#define OV7670_REG_AWBC8     0x4A    // AWB控制8
#define OV7670_REG_AWBC9     0x4B    // AWB控制9
#define OV7670_REG_AWBC10    0x4C    // AWB控制10
#define OV7670_REG_AWBC11    0x4D    // AWB控制11
#define OV7670_REG_RSVD3     0x4E    // 保留
#define OV7670_REG_MTX1      0x4F    // 矩阵系数1
#define OV7670_REG_MTX2      0x50    // 矩阵系数2
#define OV7670_REG_MTX3      0x51    // 矩阵系数3
#define OV7670_REG_MTX4      0x52    // 矩阵系数4
#define OV7670_REG_MTX5      0x53    // 矩阵系数5
#define OV7670_REG_MTX6      0x54    // 矩阵系数6
#define OV7670_REG_MTX7      0x55    // 矩阵系数7
#define OV7670_REG_MTX8      0x56    // 矩阵系数8
#define OV7670_REG_MTX9      0x57    // 矩阵系数9
#define OV7670_REG_MTXS      0x58    // 矩阵符号
#define OV7670_REG_LCC1      0x62    // 镜头校正1
#define OV7670_REG_LCC2      0x63    // 镜头校正2
#define OV7670_REG_LCC3      0x64    // 镜头校正3
#define OV7670_REG_LCC4      0x65    // 镜头校正4
#define OV7670_REG_LCC5      0x66    // 镜头校正5
#define OV7670_REG_MANU      0x67    // 手动U值
#define OV7670_REG_MANV      0x68    // 手动V值
#define OV7670_REG_GFIX      0x69    // 增益修复
#define OV7670_REG_GGAIN     0x6A    // G通道AWB增益
#define OV7670_REG_DBLV      0x6B    // PLL控制
#define OV7670_REG_AWBCTR3   0x6C    // AWB控制3
#define OV7670_REG_AWBCTR2   0x6D    // AWB控制2
#define OV7670_REG_AWBCTR1   0x6E    // AWB控制1
#define OV7670_REG_AWBCTR0   0x6F    // AWB控制0
#define OV7670_REG_SCALING_XSC  0x70  // 水平缩放控制
#define OV7670_REG_SCALING_YSC  0x71  // 垂直缩放控制
#define OV7670_REG_SCALING_DCWCTR 0x72 // 缩放控制
#define OV7670_REG_SCALING_PCLK_DIV 0x73 // 像素时钟分频
#define OV7670_REG_REG74     0x74    // 寄存器74
#define OV7670_REG_REG75     0x75    // 寄存器75
#define OV7670_REG_REG76     0x76    // 寄存器76
#define OV7670_REG_SLOP      0x7A    // 伽玛曲线斜率
#define OV7670_REG_GAM1      0x7B    // 伽玛曲线1
#define OV7670_REG_GAM2      0x7C    // 伽玛曲线2
#define OV7670_REG_GAM3      0x7D    // 伽玛曲线3
#define OV7670_REG_GAM4      0x7E    // 伽玛曲线4
#define OV7670_REG_GAM5      0x7F    // 伽玛曲线5
#define OV7670_REG_GAM6      0x80    // 伽玛曲线6
#define OV7670_REG_GAM7      0x81    // 伽玛曲线7
#define OV7670_REG_GAM8      0x82    // 伽玛曲线8
#define OV7670_REG_GAM9      0x83    // 伽玛曲线9
#define OV7670_REG_GAM10     0x84    // 伽玛曲线10
#define OV7670_REG_GAM11     0x85    // 伽玛曲线11
#define OV7670_REG_GAM12     0x86    // 伽玛曲线12
#define OV7670_REG_GAM13     0x87    // 伽玛曲线13
#define OV7670_REG_GAM14     0x88    // 伽玛曲线14
#define OV7670_REG_GAM15     0x89    // 伽玛曲线15
#define OV7670_REG_RGB444    0x8C    // RGB444控制
#define OV7670_REG_DM_LNL    0x92    // 暗像素阈值低
#define OV7670_REG_DM_LNH    0x93    // 暗像素阈值高
#define OV7670_REG_LCC6      0x94    // 镜头校正6
#define OV7670_REG_LCC7      0x95    // 镜头校正7
#define OV7670_REG_AWB_BIAS  0x96    // AWB偏差
#define OV7670_REG_HISTO_LOW 0x9A    // 直方图低阈值
#define OV7670_REG_HISTO_HIGH 0x9B   // 直方图高阈值
#define OV7670_REG_TSLB      0x3A    // 测试条行缓冲
#define OV7670_REG_ADCTB0    0x3B    // ADC控制
#define OV7670_REG_ADCTB1    0x3C    // ADC控制
#define OV7670_REG_CHLF      0xBD    // 电流控制
#define OV7670_REG_ADC       0xBE    // ADC控制
#define OV7670_REG_ACOM      0xBF    // ADC比较器
#define OV7670_REG_OFON      0xC0    // 偏移控制
#define OV7670_REG_TSLB_DSP  0xC1    // TSLB DSP
#define OV7670_REG_TSLB_ROW  0xC2    // TSLB行
#define OV7670_REG_AEW       0xC4    // AGC/AEC稳定区域上限
#define OV7670_REG_AEB       0xC5    // AGC/AEC稳定区域下限
#define OV7670_REG_VPT       0xC6    // 快速模式AEC最高增益
#define OV7670_REG_EXHCL     0xC7    // AEC排除像素
#define OV7670_REG_EXHCH     0xC8    // AEC排除像素
#define OV7670_REG_RSVD4     0xC9    // 保留
#define OV7670_REG_ADCFL     0xCA    // ADC增益
#define OV7670_REG_EDGE      0xCB    // 边缘增强上限
#define OV7670_REG_EDGE1     0xCC    // 边缘增强阈值
#define OV7670_REG_DM_RO     0xCD    // 暗电流输出偏移
#define OV7670_REG_MTX10     0xCE    // 矩阵系数10
#define OV7670_REG_MTX11     0xCF    // 矩阵系数11
#define OV7670_REG_MTX12     0xD0    // 矩阵系数12
#define OV7670_REG_MTX13     0xD1    // 矩阵系数13
#define OV7670_REG_MTX14     0xD2    // 矩阵系数14
#define OV7670_REG_MTX15     0xD3    // 矩阵系数15
#define OV7670_REG_MTX16     0xD4    // 矩阵系数16
#define OV7670_REG_MTX17     0xD5    // 矩阵系数17
#define OV7670_REG_MTX18     0xD6    // 矩阵系数18
#define OV7670_REG_MTX19     0xD7    // 矩阵系数19
#define OV7670_REG_MTX20     0xD8    // 矩阵系数20
#define OV7670_REG_MTX21     0xD9    // 矩阵系数21
#define OV7670_REG_MTX22     0xDA    // 矩阵系数22
#define OV7670_REG_MTX23     0xDB    // 矩阵系数23
#define OV7670_REG_MTX24     0xDC    // 矩阵系数24
#define OV7670_REG_MTX25     0xDD    // 矩阵系数25
#define OV7670_REG_MTX26     0xDE    // 矩阵系数26
#define OV7670_REG_MTX27     0xDF    // 矩阵系数27
#define OV7670_REG_MTX28     0xE0    // 矩阵系数28
#define OV7670_REG_MTX29     0xE1    // 矩阵系数29
#define OV7670_REG_MTX30     0xE2    // 矩阵系数30
#define OV7670_REG_MTX31     0xE3    // 矩阵系数31
#define OV7670_REG_MTX32     0xE4    // 矩阵系数32
#define OV7670_REG_MTX33     0xE5    // 矩阵系数33
#define OV7670_REG_MTX34     0xE6    // 矩阵系数34
#define OV7670_REG_MTX35     0xE7    // 矩阵系数35
#define OV7670_REG_MTX36     0xE8    // 矩阵系数36
#define OV7670_REG_MTX37     0xE9    // 矩阵系数37
#define OV7670_REG_MTX38     0xEA    // 矩阵系数38
#define OV7670_REG_MTX39     0xEB    // 矩阵系数39
#define OV7670_REG_MTX40     0xEC    // 矩阵系数40
#define OV7670_REG_MTX41     0xED    // 矩阵系数41
#define OV7670_REG_MTX42     0xEE    // 矩阵系数42
#define OV7670_REG_MTX43     0xEF    // 矩阵系数43
#define OV7670_REG_MTX44     0xF0    // 矩阵系数44
#define OV7670_REG_MTX45     0xF1    // 矩阵系数45
#define OV7670_REG_MTX46     0xF2    // 矩阵系数46
#define OV7670_REG_MTX47     0xF3    // 矩阵系数47
#define OV7670_REG_MTX48     0xF4    // 矩阵系数48
#define OV7670_REG_MTX49     0xF5    // 矩阵系数49
#define OV7670_REG_MTX50     0xF6    // 矩阵系数50
#define OV7670_REG_MTX51     0xF7    // 矩阵系数51
#define OV7670_REG_MTX52     0xF8    // 矩阵系数52
#define OV7670_REG_MTX53     0xF9    // 矩阵系数53
#define OV7670_REG_MTX54     0xFA    // 矩阵系数54
#define OV7670_REG_MTX55     0xFB    // 矩阵系数55
#define OV7670_REG_MTX56     0xFC    // 矩阵系数56
#define OV7670_REG_MTX57     0xFD    // 矩阵系数57
#define OV7670_REG_MTX58     0xFE    // 矩阵系数58
#define OV7670_REG_MTX59     0xFF    // 矩阵系数59

// COM7寄存器位定义
#define OV7670_COM7_RESET    0x80    // 软件复位
#define OV7670_COM7_SIZE_MASK 0x3C   // 分辨率掩码
#define OV7670_COM7_VGA      0x00    // VGA 640x480
#define OV7670_COM7_QVGA     0x04    // QVGA 320x240
#define OV7670_COM7_QQVGA    0x08    // QQVGA 160x120
#define OV7670_COM7_CIF      0x10    // CIF 352x288
#define OV7670_COM7_QCIF     0x14    // QCIF 176x144
#define OV7670_COM7_QQCIF    0x18    // QQCIF 88x72
#define OV7670_COM7_RGB      0x00    // RGB格式
#define OV7670_COM7_YUV      0x02    // YUV格式
#define OV7670_COM7_BAYER    0x01    // Bayer格式

// COM13寄存器位定义
#define OV7670_COM13_UVSAT   0x40    // UV饱和度
#define OV7670_COM13_GAINCEILING_MASK 0x30 // 增益上限
#define OV7670_COM13_GAINCEILING_2X  0x00
#define OV7670_COM13_GAINCEILING_4X  0x10
#define OV7670_COM13_GAINCEILING_8X  0x20
#define OV7670_COM13_GAINCEILING_16X 0x30
#define OV7670_COM13_COLOR_MATRIX 0x08 // 颜色矩阵使能

// COM15寄存器位定义
#define OV7670_COM15_RGB565   0x10   // RGB565格式
#define OV7670_COM15_RGB555   0x20   // RGB555格式
#define OV7670_COM15_RGB444   0x30   // RGB444格式
#define OV7670_COM15_FULL_RANGE 0xC0 // 全范围输出

// CLKRC寄存器定义
#define OV7670_CLKRC_SCALER   0x40   // 使用内部时钟
#define OV7670_CLKRC_MASK     0x3F   // 时钟分频掩码

// OV7670状态
typedef enum {
    OV7670_STATE_IDLE,
    OV7670_STATE_INITIALIZING,
    OV7670_STATE_RESET,
    OV7670_STATE_CONFIGURING,
    OV7670_STATE_READY,
    OV7670_STATE_CAPTURING,
    OV7670_STATE_ERROR
} OV7670_State_t;

// 图像格式
typedef enum {
    OV7670_FORMAT_YUV422,
    OV7670_FORMAT_RGB565,
    OV7670_FORMAT_RGB444,
    OV7670_FORMAT_BAYER
} OV7670_Format_t;

// 分辨率
typedef enum {
    OV7670_RES_VGA,      // 640x480
    OV7670_RES_QVGA,     // 320x240
    OV7670_RES_QQVGA,    // 160x120
    OV7670_RES_CIF,      // 352x288
    OV7670_RES_QCIF      // 176x144
} OV7670_Resolution_t;

// 函数声明
void OV7670_Init(void);
OV7670_State_t OV7670_GetState(void);

// I2C寄存器读写
bool OV7670_WriteReg(uint8_t reg_addr, uint8_t data);
bool OV7670_ReadReg(uint8_t reg_addr, uint8_t *data);

// 配置函数
bool OV7670_Reset(void);
bool OV7670_SetFormat(OV7670_Format_t format);
bool OV7670_SetResolution(OV7670_Resolution_t resolution);
bool OV7670_SetFrameRate(uint8_t fps);

// 图像捕获
bool OV7670_CaptureFrame(uint8_t *buffer, uint32_t buffer_size);
bool OV7670_CaptureRGB(uint8_t *rgb_buffer, uint32_t buffer_size);

// 灰度图像捕获 (用于行线检测)
bool OV7670_CaptureGrayscale(uint8_t *gray_buffer, uint32_t buffer_size);
bool OV7670_CaptureGrayscaleROI(uint8_t *gray_buffer, uint32_t buffer_size,
                                uint16_t roi_x, uint16_t roi_y,
                                uint16_t roi_width, uint16_t roi_height);

// 行同步和场同步检测
bool OV7670_WaitVSync(uint32_t timeout_ms);
bool OV7670_WaitHREF(uint32_t timeout_ms);

// 高级配置
bool OV7670_SetAWB(bool enable);
bool OV7670_SetAGC(bool enable);
bool OV7670_SetAEC(bool enable);
bool OV7670_SetBrightness(int8_t brightness);
bool OV7670_SetContrast(uint8_t contrast);
bool OV7670_SetSaturation(uint8_t saturation);

// 获取信息
uint16_t OV7670_GetWidth(void);
uint16_t OV7670_GetHeight(void);
uint32_t OV7670_GetFrameSize(void);
const char* OV7670_GetError(void);

// 测试函数
bool OV7670_TestPattern(bool enable);

#endif // OV7670_H
