#include "ov7670.h"
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "config.h"

// 静态变量
static OV7670_State_t ov7670_state = OV7670_STATE_IDLE;
static OV7670_Format_t current_format = OV7670_FORMAT_RGB565;
static OV7670_Resolution_t current_resolution = OV7670_RES_QVGA;
static uint16_t frame_width = 320;
static uint16_t frame_height = 240;
static char last_error[128] = "";
static bool frame_ready = false;

// 模拟模式相关
static bool simulation_enabled = true;
static float simulation_deviation = 0.0f;

// 帧缓冲区（简化版）
static uint8_t frame_buffer[IMAGE_BUFFER_SIZE];

// 默认寄存器配置表（QVGA RGB565）
static const uint8_t ov7670_default_config[] = {
    OV7670_REG_COM7,       OV7670_COM7_RESET,
    OV7670_REG_CLKRC,      0x80,
    OV7670_REG_COM7,       OV7670_COM7_RGB,
    OV7670_REG_COM15,      OV7670_COM15_RGB565 | 0xC0,
    OV7670_REG_TSLB,       0x04,
    OV7670_REG_COM11,      0x0A,
    OV7670_REG_COM7,       OV7670_COM7_RGB,
    OV7670_REG_HSTART,     0x11,
    OV7670_REG_HSTOP,      0x43,
    OV7670_REG_VSTART,     0x00,
    OV7670_REG_VSTOP,      0x4B,
    OV7670_REG_HREF,       0x24,
    OV7670_REG_VREF,       0x0A,
    OV7670_REG_COM1,       0x05,
    OV7670_REG_COM7,       OV7670_COM7_RGB,
    OV7670_REG_SCALING_XSC, 0x3A,
    OV7670_REG_SCALING_YSC, 0x35,
    OV7670_REG_SCALING_DCWCTR, 0x11,
    OV7670_REG_SCALING_PCLK_DIV, 0xF0,
    OV7670_REG_COM14,      0x19,
    0x00,                  0x00  // 结束标记
};

void OV7670_Init(void) {
    ov7670_state = OV7670_STATE_INITIALIZING;
    
    // 清零错误信息
    last_error[0] = '\0';
    
    // 清零帧缓冲区
    memset(frame_buffer, 0, sizeof(frame_buffer));
    frame_ready = false;
    
    // 模拟模式默认启用（方便测试）
    simulation_enabled = true;
    simulation_deviation = 0.0f;
    
    // 默认分辨率和格式
    current_resolution = OV7670_RES_QVGA;
    current_format = OV7670_FORMAT_RGB565;
    frame_width = 320;
    frame_height = 240;
    
    // 如果不是模拟模式，初始化硬件I2C
    if (!simulation_enabled) {
        // 初始化I2C
        i2c_init(OV7670_I2C_INST, 100000);
        gpio_set_function(OV7670_SDA_PIN, GPIO_FUNC_I2C);
        gpio_set_function(OV7670_SCL_PIN, GPIO_FUNC_I2C);
        gpio_pull_up(OV7670_SDA_PIN);
        gpio_pull_up(OV7670_SCL_PIN);
        
        // 重置传感器
        if (!OV7670_Reset()) {
            strncpy(last_error, "Sensor reset failed", sizeof(last_error));
            ov7670_state = OV7670_STATE_ERROR;
            return;
        }
        
        // 写入默认配置
        if (!OV7670_WriteRegList(ov7670_default_config, 
                                 sizeof(ov7670_default_config) / 2)) {
            strncpy(last_error, "Default config failed", sizeof(last_error));
            ov7670_state = OV7670_STATE_ERROR;
            return;
        }
    }
    
    ov7670_state = OV7670_STATE_READY;
    
    printf("[OV7670] Camera initialized\n");
    printf("[OV7670] Resolution: %dx%d\n", frame_width, frame_height);
    printf("[OV7670] Format: RGB565\n");
    printf("[OV7670] Simulation: %s\n", simulation_enabled ? "Enabled" : "Disabled");
}

void OV7670_DeInit(void) {
    if (!simulation_enabled) {
        i2c_deinit(OV7670_I2C_INST);
    }
    
    ov7670_state = OV7670_STATE_IDLE;
}

// I2C写寄存器
bool OV7670_WriteReg(uint8_t reg, uint8_t value) {
    if (simulation_enabled) {
        return true;
    }
    
    uint8_t buf[2] = {reg, value};
    int result = i2c_write_blocking(OV7670_I2C_INST, OV7670_I2C_ADDR, buf, 2, false);
    
    if (result != 2) {
        snprintf(last_error, sizeof(last_error), "Write reg 0x%02X failed", reg);
        return false;
    }
    
    sleep_us(100);
    return true;
}

// I2C读寄存器
uint8_t OV7670_ReadReg(uint8_t reg) {
    if (simulation_enabled) {
        // 模拟模式返回默认值
        if (reg == OV7670_REG_PID) return 0x76;
        if (reg == OV7670_REG_VER) return 0x73;
        if (reg == OV7670_REG_MIDH) return 0x7F;
        if (reg == OV7670_REG_MIDL) return 0xA2;
        return 0x00;
    }
    
    uint8_t value = 0;
    i2c_write_blocking(OV7670_I2C_INST, OV7670_I2C_ADDR, &reg, 1, true);
    i2c_read_blocking(OV7670_I2C_INST, OV7670_I2C_ADDR, &value, 1, false);
    
    return value;
}

// 写寄存器列表
bool OV7670_WriteRegList(const uint8_t *reg_table, uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        uint8_t reg = reg_table[i * 2];
        uint8_t value = reg_table[i * 2 + 1];
        
        if (reg == 0x00 && value == 0x00) {
            break;  // 结束标记
        }
        
        if (!OV7670_WriteReg(reg, value)) {
            return false;
        }
    }
    return true;
}

// 传感器重置
bool OV7670_Reset(void) {
    if (simulation_enabled) {
        return true;
    }
    
    // 软件重置
    if (!OV7670_WriteReg(OV7670_REG_COM7, OV7670_COM7_RESET)) {
        return false;
    }
    
    sleep_ms(10);
    
    // 验证产品ID
    uint8_t pid = OV7670_ReadReg(OV7670_REG_PID);
    uint8_t ver = OV7670_ReadReg(OV7670_REG_VER);
    
    if (pid != 0x76) {
        snprintf(last_error, sizeof(last_error), "Invalid PID: 0x%02X", pid);
        return false;
    }
    
    printf("[OV7670] Product ID: 0x%02X, Version: 0x%02X\n", pid, ver);
    
    return true;
}

// 设置图像格式
bool OV7670_SetFormat(OV7670_Format_t format) {
    if (simulation_enabled) {
        current_format = format;
        return true;
    }
    
    uint8_t com7 = OV7670_ReadReg(OV7670_REG_COM7) & ~0x0C;
    uint8_t com15 = OV7670_ReadReg(OV7670_REG_COM15) & ~0x30;
    
    switch (format) {
        case OV7670_FORMAT_RGB565:
            com7 |= OV7670_COM7_RGB;
            com15 |= OV7670_COM15_RGB565;
            break;
        case OV7670_FORMAT_YUV422:
            // 默认YUV422
            break;
        case OV7670_FORMAT_BAYER:
            // Bayer RAW
            break;
    }
    
    if (!OV7670_WriteReg(OV7670_REG_COM7, com7)) return false;
    if (!OV7670_WriteReg(OV7670_REG_COM15, com15)) return false;
    
    current_format = format;
    return true;
}

// 设置分辨率
bool OV7670_SetResolution(OV7670_Resolution_t resolution) {
    current_resolution = resolution;
    
    switch (resolution) {
        case OV7670_RES_QVGA:
            frame_width = 320;
            frame_height = 240;
            break;
        case OV7670_RES_QCIF:
            frame_width = 176;
            frame_height = 144;
            break;
        case OV7670_RES_VGA:
            frame_width = 640;
            frame_height = 480;
            break;
    }
    
    if (simulation_enabled) {
        return true;
    }
    
    // 实际硬件需要配置相关寄存器
    // 简化处理
    
    return true;
}

// 亮度控制
bool OV7670_SetBrightness(int8_t level) {
    if (simulation_enabled) return true;
    
    uint8_t brightness = (uint8_t)((level + 128) / 2);
    return OV7670_WriteReg(OV7670_REG_BRIGHTNESS, brightness);
}

// 对比度控制
bool OV7670_SetContrast(uint8_t level) {
    if (simulation_enabled) return true;
    
    return OV7670_WriteReg(OV7670_REG_CONTRAST, level);
}

// 色调控制
bool OV7670_SetHue(int8_t level) {
    // 简化处理
    return true;
}

// 自动曝光
bool OV7670_EnableAutoExposure(bool enable) {
    if (simulation_enabled) return true;
    
    uint8_t com8 = OV7670_ReadReg(OV7670_REG_COM8);
    if (enable) {
        com8 |= 0x04;  // AEC enable
    } else {
        com8 &= ~0x04;
    }
    
    return OV7670_WriteReg(OV7670_REG_COM8, com8);
}

// 自动白平衡
bool OV7670_EnableAutoWhiteBalance(bool enable) {
    if (simulation_enabled) return true;
    
    uint8_t com8 = OV7670_ReadReg(OV7670_REG_COM8);
    if (enable) {
        com8 |= 0x01;  // AWB enable
    } else {
        com8 &= ~0x01;
    }
    
    return OV7670_WriteReg(OV7670_REG_COM8, com8);
}

// 镜像
bool OV7670_SetMirror(bool enable) {
    if (simulation_enabled) return true;
    
    uint8_t mvfp = OV7670_ReadReg(OV7670_REG_MVFP);
    if (enable) {
        mvfp |= 0x20;  // Mirror
    } else {
        mvfp &= ~0x20;
    }
    
    return OV7670_WriteReg(OV7670_REG_MVFP, mvfp);
}

// 翻转
bool OV7670_SetFlip(bool enable) {
    if (simulation_enabled) return true;
    
    uint8_t mvfp = OV7670_ReadReg(OV7670_REG_MVFP);
    if (enable) {
        mvfp |= 0x10;  // Flip
    } else {
        mvfp &= ~0x10;
    }
    
    return OV7670_WriteReg(OV7670_REG_MVFP, mvfp);
}

// 开始采集
bool OV7670_StartCapture(void) {
    if (ov7670_state != OV7670_STATE_READY && ov7670_state != OV7670_STATE_CAPTURING) {
        return false;
    }
    
    ov7670_state = OV7670_STATE_CAPTURING;
    frame_ready = false;
    
    // 模拟模式：立即生成测试图像
    if (simulation_enabled) {
        OV7670_GenerateTestImage();
        frame_ready = true;
        ov7670_state = OV7670_STATE_READY;
    }
    
    return true;
}

// 停止采集
bool OV7670_StopCapture(void) {
    ov7670_state = OV7670_STATE_READY;
    return true;
}

// 检查帧是否就绪
bool OV7670_IsFrameReady(void) {
    return frame_ready;
}

// 获取帧缓冲区
uint8_t* OV7670_GetFrameBuffer(void) {
    return frame_buffer;
}

// 获取帧宽
uint16_t OV7670_GetFrameWidth(void) {
    return frame_width;
}

// 获取帧高
uint16_t OV7670_GetFrameHeight(void) {
    return frame_height;
}

// 简化版采集（用于行线检测的灰度图像）
bool OV7670_CaptureGrayscale(uint8_t *buffer, uint16_t width, uint16_t height) {
    if (buffer == NULL || width == 0 || height == 0) {
        return false;
    }
    
    // 确保分辨率不超过最大
    if (width > IMAGE_WIDTH) width = IMAGE_WIDTH;
    if (height > IMAGE_HEIGHT) height = IMAGE_HEIGHT;
    
    // 模拟模式：生成测试图像
    if (simulation_enabled) {
        // 白色背景
        memset(buffer, 255, width * height);
        
        // 根据偏差绘制黑色行线
        float line_center_x = (float)width / 2.0f + simulation_deviation * 10.0f;
        uint16_t line_width_pixels = 20;
        uint16_t start_x = (uint16_t)(line_center_x - (float)line_width_pixels / 2.0f);
        
        // 限制范围
        if (start_x >= width) start_x = width - 1;
        uint16_t end_x = start_x + line_width_pixels;
        if (end_x > width) end_x = width;
        
        // 只在ROI区域绘制行线
        uint16_t roi_y_start = IMAGE_ROI_Y_START;
        uint16_t roi_y_end = roi_y_start + IMAGE_ROI_Y_HEIGHT;
        if (roi_y_end > height) roi_y_end = height;
        
        for (uint16_t y = roi_y_start; y < roi_y_end; y++) {
            for (uint16_t x = start_x; x < end_x; x++) {
                buffer[y * width + x] = 0;  // 黑色行线
            }
        }
        
        return true;
    }
    
    // 实际硬件采集（简化版）
    // 这里需要实现实际的DVP接口读取
    
    return true;
}

// ROI采集
bool OV7670_CaptureROI(uint8_t *buffer, uint16_t x, uint16_t y, 
                        uint16_t width, uint16_t height) {
    // 简化处理
    return OV7670_CaptureGrayscale(buffer, width, height);
}

// 状态获取
OV7670_State_t OV7670_GetState(void) {
    return ov7670_state;
}

const char* OV7670_GetLastError(void) {
    return last_error;
}

uint16_t OV7670_GetProductID(void) {
    return (uint16_t)OV7670_ReadReg(OV7670_REG_PID) << 8 | OV7670_ReadReg(OV7670_REG_VER);
}

uint16_t OV7670_GetManufacturerID(void) {
    return (uint16_t)OV7670_ReadReg(OV7670_REG_MIDH) << 8 | OV7670_ReadReg(OV7670_REG_MIDL);
}

// DVP接口初始化
void OV7670_DVP_Init(void) {
    // 初始化VSYNC、HREF、PCLK引脚
    gpio_init(OV7670_VSYNC_PIN);
    gpio_set_dir(OV7670_VSYNC_PIN, GPIO_IN);
    
    gpio_init(OV7670_HREF_PIN);
    gpio_set_dir(OV7670_HREF_PIN, GPIO_IN);
    
    gpio_init(OV7670_PCLK_PIN);
    gpio_set_dir(OV7670_PCLK_PIN, GPIO_IN);
    
    // 初始化数据引脚
    for (int i = 0; i < 8; i++) {
        gpio_init(OV7670_D0_PIN + i);
        gpio_set_dir(OV7670_D0_PIN + i, GPIO_IN);
    }
    
    printf("[OV7670] DVP interface initialized\n");
}

void OV7670_DVP_EnableVSYNC_IRQ(bool enable) {
    // 简化处理
}

void OV7670_DVP_EnableHREF_IRQ(bool enable) {
    // 简化处理
}

// 生成测试图像（内部函数）
void OV7670_GenerateTestImage(void) {
    // 生成用于行线检测的测试图像
    // 白色背景 + 黑色行线（根据模拟偏差）
    
    memset(frame_buffer, 255, sizeof(frame_buffer));
    
    float line_center_x = (float)IMAGE_WIDTH / 2.0f + simulation_deviation * 10.0f;
    uint16_t line_width_pixels = 20;
    uint16_t start_x = (uint16_t)(line_center_x - (float)line_width_pixels / 2.0f);
    
    if (start_x >= IMAGE_WIDTH) start_x = IMAGE_WIDTH - 1;
    uint16_t end_x = start_x + line_width_pixels;
    if (end_x > IMAGE_WIDTH) end_x = IMAGE_WIDTH;
    
    // 在ROI区域绘制
    uint16_t roi_y_start = IMAGE_ROI_Y_START;
    uint16_t roi_y_end = roi_y_start + IMAGE_ROI_Y_HEIGHT;
    if (roi_y_end > IMAGE_HEIGHT) roi_y_end = IMAGE_HEIGHT;
    
    for (uint16_t y = roi_y_start; y < roi_y_end; y++) {
        for (uint16_t x = start_x; x < end_x; x++) {
            frame_buffer[y * IMAGE_WIDTH + x] = 0;
        }
    }
}

// 模拟模式控制
void OV7670_EnableSimulation(bool enable) {
    simulation_enabled = enable;
}

bool OV7670_IsSimulationEnabled(void) {
    return simulation_enabled;
}

void OV7670_SetSimulationDeviation(float deviation_cm) {
    simulation_deviation = deviation_cm;
}
