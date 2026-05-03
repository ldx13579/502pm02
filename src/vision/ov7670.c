#include "ov7670.h"
#include <string.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"

// I2C实例
#define OV7670_I2C_INST i2c0
#define OV7670_I2C_SPEED 100000

// 静态变量
static OV7670_State_t ov7670_state = OV7670_STATE_IDLE;
static OV7670_Format_t ov7670_format = OV7670_FORMAT_YUV422;
static OV7670_Resolution_t ov7670_resolution = OV7670_RES_QVGA;
static uint16_t image_width = 320;
static uint16_t image_height = 240;
static const char *last_error = "None";
static bool use_simulation = true;  // 模拟模式（无硬件时使用）

// 图像缓冲区（用于模拟）
static uint8_t sim_buffer[IMAGE_BUFFER_SIZE];

// OV7670寄存器配置表
typedef struct {
    uint8_t reg;
    uint8_t val;
} ov7670_reg_t;

// 基础配置
static const ov7670_reg_t ov7670_qvga_yuv422[] = {
    {OV7670_REG_COM7,      OV7670_COM7_RESET},  // 软件复位
    {0x00, 0x00},  // 延时
    {OV7670_REG_COM7,      OV7670_COM7_QVGA | OV7670_COM7_YUV},
    {OV7670_REG_CLKRC,     0x80},  // 4:3格式
    {OV7670_REG_COM3,      0x04},  // 缩放使能
    {OV7670_REG_COM14,     0x19},  // DCW和PCLK分频
    {OV7670_REG_SCALING_XSC, 0x3A},  // 水平缩放
    {OV7670_REG_SCALING_YSC, 0x35},  // 垂直缩放
    {OV7670_REG_SCALING_DCWCTR, 0x11},  // DCW控制
    {OV7670_REG_SCALING_PCLK_DIV, 0xF1},  // PCLK分频
    {OV7670_REG_COM9,      0x2A},  // 4x AGC最大增益
    {OV7670_REG_COM12,     0x03},  // 输出使能
    {OV7670_REG_COM13,     0xC8},  // 颜色矩阵使能
    {OV7670_REG_COM15,     0xC0},  // 全范围
    {OV7670_REG_COM16,     0x08},  // 边缘增强
    {OV7670_REG_MTX1,      0x80},
    {OV7670_REG_MTX2,      0x80},
    {OV7670_REG_MTX3,      0x00},
    {OV7670_REG_MTX4,      0x22},
    {OV7670_REG_MTX5,      0x5E},
    {OV7670_REG_MTX6,      0x80},
    {OV7670_REG_MTX7,      0x15},
    {OV7670_REG_MTX8,      0x54},
    {OV7670_REG_MTX9,      0x50},
    {OV7670_REG_MTXS,      0x1E},
    {OV7670_REG_AWBC1,     0x14},
    {OV7670_REG_AWBC2,     0xF0},
    {OV7670_REG_AWBC3,     0x34},
    {OV7670_REG_AWBC4,     0x58},
    {OV7670_REG_AWBC5,     0x28},
    {OV7670_REG_AWBC6,     0x3A},
    {OV7670_REG_RSVD3,     0x06},
    {OV7670_REG_AWBC7,     0x06},
    {OV7670_REG_AWBC8,     0x82},
    {OV7670_REG_AWBC9,     0x42},
    {OV7670_REG_AWBC10,    0x42},
    {OV7670_REG_AWBC11,    0x00},
    {OV7670_REG_RGB444,    0x00},
    {OV7670_REG_COM4,      0xD0},
    {OV7670_REG_COM8,      0xF0},  // AGC、AWB、AEC使能
    {OV7670_REG_COM6,      0x4B},
    {OV7670_REG_COM5,      0x61},
    {OV7670_REG_COM10,     0x00},  // VSYNC高有效
    {OV7670_REG_COM2,      0x03},
    {OV7670_REG_REG74,     0x00},
    {OV7670_REG_REG75,     0x05},
    {OV7670_REG_REG76,     0xE1},
    {OV7670_REG_SLOP,      0x20},
    {OV7670_REG_GAM1,      0x10},
    {OV7670_REG_GAM2,      0x1E},
    {OV7670_REG_GAM3,      0x35},
    {OV7670_REG_GAM4,      0x5A},
    {OV7670_REG_GAM5,      0x69},
    {OV7670_REG_GAM6,      0x76},
    {OV7670_REG_GAM7,      0x80},
    {OV7670_REG_GAM8,      0x88},
    {OV7670_REG_GAM9,      0x8F},
    {OV7670_REG_GAM10,     0x94},
    {OV7670_REG_GAM11,     0x98},
    {OV7670_REG_GAM12,     0x9B},
    {OV7670_REG_GAM13,     0x9D},
    {OV7670_REG_GAM14,     0x9E},
    {OV7670_REG_GAM15,     0x9F},
    {OV7670_REG_LCC1,      0x00},
    {OV7670_REG_LCC2,      0x00},
    {OV7670_REG_LCC3,      0x00},
    {OV7670_REG_LCC4,      0x00},
    {OV7670_REG_LCC5,      0x00},
    {OV7670_REG_LCC6,      0x00},
    {OV7670_REG_LCC7,      0x00},
    {OV7670_REG_HAECH,     0x00},
    {OV7670_REG_LAEC,      0x00},
    {OV7670_REG_VREF,      0x00},
    {OV7670_REG_COM1,      0x00},
    {OV7670_REG_COM11,     0x00},
    {OV7670_REG_HSTART,    0x11},
    {OV7670_REG_HSTOP,     0x61},
    {OV7670_REG_VSTART,    0x03},
    {OV7670_REG_VSTOP,     0x7B},
    {OV7670_REG_PSHFT,     0x00},
    {OV7670_REG_MIDH,      0x7F},
    {OV7670_REG_MIDL,      0xA2},
    {OV7670_REG_AEW,       0x34},
    {OV7670_REG_AEB,       0x3C},
    {OV7670_REG_VPT,       0xA4},
    {OV7670_REG_BD50MAX,   0x05},
    {OV7670_REG_BD60MAX,   0x07},
    {OV7670_REG_ADVFL,     0x00},
    {OV7670_REG_ADVFH,     0x00},
    {OV7670_REG_YAVE,      0x00},
    {OV7670_REG_HSYST,      0x00},
    {OV7670_REG_HSYEN,      0x00},
    {OV7670_REG_HREF,       0x00},
    {OV7670_REG_CHLF,      0x0C},
    {OV7670_REG_ADC,       0x05},
    {OV7670_REG_ACOM,      0x02},
    {OV7670_REG_OFON,      0x00},
    {OV7670_REG_TSLB,      0x0D},
    {OV7670_REG_COM17,     0x00},
    {OV7670_REG_AWBCTR3,   0x03},
    {OV7670_REG_AWBCTR2,   0x03},
    {OV7670_REG_AWBCTR1,   0x03},
    {OV7670_REG_AWBCTR0,   0x03},
    {OV7670_REG_SCALING_XSC, 0x3A},
    {OV7670_REG_SCALING_YSC, 0x35},
    {0x00, 0x00}  // 结束标记
};

// 初始化I2C
static bool ov7670_init_i2c(void) {
    i2c_init(OV7670_I2C_INST, OV7670_I2C_SPEED);
    gpio_set_function(OV7670_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(OV7670_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(OV7670_SDA_PIN);
    gpio_pull_up(OV7670_SCL_PIN);
    
    return true;
}

// 初始化控制引脚
static void ov7670_init_gpio(void) {
    // 初始化摄像头数据引脚（输入）
    for (int i = 0; i < 8; i++) {
        gpio_init(OV7670_D0_PIN + i);
        gpio_set_dir(OV7670_D0_PIN + i, GPIO_IN);
    }
    
    // 初始化同步信号引脚（输入）
    gpio_init(OV7670_VSYNC_PIN);
    gpio_set_dir(OV7670_VSYNC_PIN, GPIO_IN);
    gpio_init(OV7670_HREF_PIN);
    gpio_set_dir(OV7670_HREF_PIN, GPIO_IN);
    gpio_init(OV7670_PCLK_PIN);
    gpio_set_dir(OV7670_PCLK_PIN, GPIO_IN);
    
    // 初始化控制引脚（输出）
    gpio_init(OV7670_RESET_PIN);
    gpio_set_dir(OV7670_RESET_PIN, GPIO_OUT);
    gpio_put(OV7670_RESET_PIN, 1);  // 高电平运行
    
    gpio_init(OV7670_PWDN_PIN);
    gpio_set_dir(OV7670_PWDN_PIN, GPIO_OUT);
    gpio_put(OV7670_PWDN_PIN, 0);  // 低电平上电
}

// 初始化XCLK（摄像头时钟）
static void ov7670_init_xclk(void) {
    // 使用PWM生成24MHz时钟
    gpio_set_function(OV7670_XCLK_PIN, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(OV7670_XCLK_PIN);
    uint chan = pwm_gpio_to_channel(OV7670_XCLK_PIN);
    
    // 125MHz系统时钟，50%占空比
    // 24MHz = 125MHz / (5 + 1) 左右
    pwm_config config = pwm_get_default_config();
    pwm_config_set_wrap(&config, 4);  // 周期=5
    pwm_init(slice, &config, false);
    pwm_set_chan_level(slice, chan, 2);  // 50%占空比
    pwm_set_enabled(slice, true);
}

void OV7670_Init(void) {
    ov7670_state = OV7670_STATE_INITIALIZING;
    
    printf("[OV7670] Initializing OV7670 camera...\n");
    
    // 检测是否使用模拟模式
    // 这里简化处理，默认使用模拟模式
    // 实际硬件需要检测I2C响应
    use_simulation = true;
    
    if (!use_simulation) {
        // 初始化GPIO
        ov7670_init_gpio();
        
        // 初始化I2C
        if (!ov7670_init_i2c()) {
            last_error = "I2C initialization failed";
            ov7670_state = OV7670_STATE_ERROR;
            printf("[OV7670] Error: %s\n", last_error);
            return;
        }
        
        // 初始化XCLK
        ov7670_init_xclk();
        
        // 软件复位
        sleep_ms(100);
        if (!OV7670_Reset()) {
            last_error = "Camera reset failed";
            ov7670_state = OV7670_STATE_ERROR;
            printf("[OV7670] Error: %s\n", last_error);
            return;
        }
        
        // 写入配置表
        for (int i = 0; ov7670_qvga_yuv422[i].reg != 0 || ov7670_qvga_yuv422[i].val != 0; i++) {
            if (ov7670_qvga_yuv422[i].reg == 0) {
                sleep_ms(10);
                continue;
            }
            if (!OV7670_WriteReg(ov7670_qvga_yuv422[i].reg, ov7670_qvga_yuv422[i].val)) {
                printf("[OV7670] Warning: Failed to write reg 0x%02X\n", ov7670_qvga_yuv422[i].reg);
            }
        }
        
        // 设置默认分辨率和格式
        ov7670_resolution = OV7670_RES_QVGA;
        ov7670_format = OV7670_FORMAT_YUV422;
        image_width = 320;
        image_height = 240;
        
    } else {
        // 模拟模式
        printf("[OV7670] Using simulation mode (no hardware required)\n");
        
        // 清零模拟缓冲区
        memset(sim_buffer, 0x80, sizeof(sim_buffer));
        
        // 设置模拟图像参数
        image_width = IMAGE_WIDTH;
        image_height = IMAGE_HEIGHT;
    }
    
    ov7670_state = OV7670_STATE_READY;
    printf("[OV7670] Camera ready. Resolution: %dx%d\n", image_width, image_height);
}

OV7670_State_t OV7670_GetState(void) {
    return ov7670_state;
}

// I2C寄存器写
bool OV7670_WriteReg(uint8_t reg_addr, uint8_t data) {
    if (use_simulation) return true;
    
    uint8_t buf[2] = {reg_addr, data};
    int result = i2c_write_blocking(OV7670_I2C_INST, OV7670_I2C_ADDR, buf, 2, false);
    
    return (result == 2);
}

// I2C寄存器读
bool OV7670_ReadReg(uint8_t reg_addr, uint8_t *data) {
    if (use_simulation) {
        *data = 0x00;
        return true;
    }
    
    // 先写寄存器地址
    i2c_write_blocking(OV7670_I2C_INST, OV7670_I2C_ADDR, &reg_addr, 1, true);
    
    // 再读数据
    int result = i2c_read_blocking(OV7670_I2C_INST, OV7670_I2C_ADDR, data, 1, false);
    
    return (result == 1);
}

// 软件复位
bool OV7670_Reset(void) {
    if (use_simulation) {
        printf("[OV7670] Simulation: Camera reset\n");
        return true;
    }
    
    // 写入COM7寄存器的复位位
    if (!OV7670_WriteReg(OV7670_REG_COM7, OV7670_COM7_RESET)) {
        return false;
    }
    
    sleep_ms(100);
    
    // 清复位位
    return OV7670_WriteReg(OV7670_REG_COM7, 0x00);
}

// 灰度图像捕获 (用于行线检测)
bool OV7670_CaptureGrayscale(uint8_t *gray_buffer, uint32_t buffer_size) {
    if (gray_buffer == NULL) {
        last_error = "NULL buffer";
        return false;
    }
    
    uint32_t required_size = image_width * image_height;
    if (buffer_size < required_size) {
        last_error = "Buffer too small";
        return false;
    }
    
    if (use_simulation) {
        // 模拟模式：生成测试图像
        // 创建一个有垂直行线的灰度图像
        
        // 清空缓冲区为灰色
        memset(gray_buffer, 0x80, required_size);
        
        // 添加随机噪声
        for (uint32_t i = 0; i < required_size; i++) {
            gray_buffer[i] = 0x80 + (rand() % 32) - 16;
        }
        
        // 添加模拟行线（中间垂直条带）
        int line_x = image_width / 2;
        int line_width = 40;
        
        // 从全局检测结果获取模拟偏差
        float dev = Line_Detection_GetDeviation();
        line_x = image_width / 2 + (int)(dev * 10);  // 假设10像素/厘米
        
        // 确保在范围内
        if (line_x < line_width / 2) line_x = line_width / 2;
        if (line_x > image_width - line_width / 2) line_x = image_width - line_width / 2;
        
        int start_x = line_x - line_width / 2;
        int end_x = start_x + line_width;
        
        // 绘制行线（在ROI区域）
        uint16_t roi_start = IMAGE_ROI_Y_START * image_width;
        uint16_t roi_end = (IMAGE_ROI_Y_START + IMAGE_ROI_Y_HEIGHT) * image_width;
        
        for (uint32_t i = roi_start; i < roi_end; i++) {
            int x = i % image_width;
            if (x >= start_x && x < end_x) {
                // 行线区域：更亮或更暗
                gray_buffer[i] = 0x40;  // 较暗
            }
        }
        
        return true;
    }
    
    // 实际硬件捕获
    ov7670_state = OV7670_STATE_CAPTURING;
    
    // 等待场同步
    if (!OV7670_WaitVSync(1000)) {
        last_error = "VSync timeout";
        ov7670_state = OV7670_STATE_ERROR;
        return false;
    }
    
    // 简单的并行数据捕获
    // 注意：OV7670的DVP接口需要精确的时序处理
    // 这里是简化版，实际应用中可能需要使用PIO
    
    uint32_t idx = 0;
    bool href_active = false;
    uint8_t y_count = 0;
    
    while (idx < required_size) {
        // 检查HREF
        int href = gpio_get(OV7670_HREF_PIN);
        
        if (href && !href_active) {
            href_active = true;
            y_count = 0;
        } else if (!href && href_active) {
            href_active = false;
            continue;
        }
        
        if (href_active) {
            // 等待PCLK上升沿
            int last_pclk = gpio_get(OV7670_PCLK_PIN);
            for (int timeout = 0; timeout < 1000; timeout++) {
                int pclk = gpio_get(OV7670_PCLK_PIN);
                if (pclk && !last_pclk) {
                    break;
                }
                last_pclk = pclk;
            }
            
            // 读取YUV422的Y分量（灰度）
            // YUV422格式: Y0, U, Y1, V, Y2, U, Y3, V...
            if (y_count % 2 == 0) {
                // 读取Y分量
                uint8_t y = 0;
                for (int i = 0; i < 8; i++) {
                    if (gpio_get(OV7670_D0_PIN + i)) {
                        y |= (1 << i);
                    }
                }
                gray_buffer[idx++] = y;
            }
            
            y_count++;
        }
        
        // 检查VSync（结束）
        if (gpio_get(OV7670_VSYNC_PIN) && idx > 0) {
            break;
        }
    }
    
    ov7670_state = OV7670_STATE_READY;
    
    return (idx > 0);
}

// ROI区域灰度捕获
bool OV7670_CaptureGrayscaleROI(uint8_t *gray_buffer, uint32_t buffer_size,
                                uint16_t roi_x, uint16_t roi_y,
                                uint16_t roi_width, uint16_t roi_height) {
    if (gray_buffer == NULL) {
        last_error = "NULL buffer";
        return false;
    }
    
    uint32_t required_size = roi_width * roi_height;
    if (buffer_size < required_size) {
        last_error = "Buffer too small";
        return false;
    }
    
    if (use_simulation) {
        // 模拟模式
        return OV7670_CaptureGrayscale(gray_buffer, buffer_size);
    }
    
    // 简化：先捕获全图，再提取ROI
    // 实际硬件可以优化为只捕获ROI
    
    uint8_t *full_buffer = malloc(image_width * image_height);
    if (full_buffer == NULL) {
        last_error = "Memory allocation failed";
        return false;
    }
    
    if (!OV7670_CaptureGrayscale(full_buffer, image_width * image_height)) {
        free(full_buffer);
        return false;
    }
    
    // 提取ROI
    for (uint16_t y = 0; y < roi_height; y++) {
        if (roi_y + y >= image_height) break;
        
        for (uint16_t x = 0; x < roi_width; x++) {
            if (roi_x + x >= image_width) break;
            
            uint32_t src_idx = (roi_y + y) * image_width + (roi_x + x);
            uint32_t dst_idx = y * roi_width + x;
            gray_buffer[dst_idx] = full_buffer[src_idx];
        }
    }
    
    free(full_buffer);
    
    return true;
}

// 等待VSync
bool OV7670_WaitVSync(uint32_t timeout_ms) {
    if (use_simulation) {
        sleep_ms(10);
        return true;
    }
    
    absolute_time_t start = get_absolute_time();
    
    // 等待VSync变高（假设高有效）
    while (!gpio_get(OV7670_VSYNC_PIN)) {
        if (absolute_time_diff_us(start, get_absolute_time()) > timeout_ms * 1000) {
            return false;
        }
        sleep_ms(1);
    }
    
    // 等待VSync变低
    while (gpio_get(OV7670_VSYNC_PIN)) {
        if (absolute_time_diff_us(start, get_absolute_time()) > timeout_ms * 1000) {
            return false;
        }
        sleep_ms(1);
    }
    
    return true;
}

bool OV7670_WaitHREF(uint32_t timeout_ms) {
    if (use_simulation) {
        sleep_ms(1);
        return true;
    }
    
    absolute_time_t start = get_absolute_time();
    
    while (!gpio_get(OV7670_HREF_PIN)) {
        if (absolute_time_diff_us(start, get_absolute_time()) > timeout_ms * 1000) {
            return false;
        }
        sleep_ms(1);
    }
    
    return true;
}

// 获取信息
uint16_t OV7670_GetWidth(void) {
    return image_width;
}

uint16_t OV7670_GetHeight(void) {
    return image_height;
}

uint32_t OV7670_GetFrameSize(void) {
    return image_width * image_height;
}

const char* OV7670_GetError(void) {
    return last_error;
}

// 测试图案
bool OV7670_TestPattern(bool enable) {
    if (use_simulation) {
        printf("[OV7670] Simulation: Test pattern %s\n", enable ? "enabled" : "disabled");
        return true;
    }
    
    uint8_t reg_val;
    if (!OV7670_ReadReg(OV7670_REG_COM17, &reg_val)) {
        return false;
    }
    
    if (enable) {
        reg_val |= 0x40;  // 测试图案使能
    } else {
        reg_val &= ~0x40;
    }
    
    return OV7670_WriteReg(OV7670_REG_COM17, reg_val);
}

// 其他配置函数（简化版）
bool OV7670_SetFormat(OV7670_Format_t format) {
    // 实际硬件需要配置COM7等寄存器
    ov7670_format = format;
    return true;
}

bool OV7670_SetResolution(OV7670_Resolution_t resolution) {
    ov7670_resolution = resolution;
    
    switch (resolution) {
        case OV7670_RES_VGA:
            image_width = 640;
            image_height = 480;
            break;
        case OV7670_RES_QVGA:
            image_width = 320;
            image_height = 240;
            break;
        case OV7670_RES_QQVGA:
            image_width = 160;
            image_height = 120;
            break;
        default:
            image_width = 320;
            image_height = 240;
            break;
    }
    
    return true;
}

bool OV7670_SetAWB(bool enable) {
    // 实际硬件需要配置COM8寄存器
    return true;
}

bool OV7670_SetAGC(bool enable) {
    return true;
}

bool OV7670_SetAEC(bool enable) {
    return true;
}

bool OV7670_SetBrightness(int8_t brightness) {
    return true;
}

bool OV7670_SetContrast(uint8_t contrast) {
    return true;
}

bool OV7670_SetSaturation(uint8_t saturation) {
    return true;
}

// RGB捕获（简化版）
bool OV7670_CaptureRGB(uint8_t *rgb_buffer, uint32_t buffer_size) {
    if (rgb_buffer == NULL) return false;
    
    // 简化：先捕获灰度，再转换为RGB
    uint8_t *gray = malloc(image_width * image_height);
    if (gray == NULL) return false;
    
    if (!OV7670_CaptureGrayscale(gray, image_width * image_height)) {
        free(gray);
        return false;
    }
    
    // 灰度转RGB
    for (uint32_t i = 0; i < image_width * image_height; i++) {
        uint8_t g = gray[i];
        rgb_buffer[i * 3 + 0] = g;  // R
        rgb_buffer[i * 3 + 1] = g;  // G
        rgb_buffer[i * 3 + 2] = g;  // B
    }
    
    free(gray);
    
    return true;
}

// 帧捕获
bool OV7670_CaptureFrame(uint8_t *buffer, uint32_t buffer_size) {
    if (ov7670_format == OV7670_FORMAT_YUV422 || 
        ov7670_format == OV7670_FORMAT_BAYER) {
        return OV7670_CaptureGrayscale(buffer, buffer_size);
    } else {
        return OV7670_CaptureRGB(buffer, buffer_size);
    }
}
