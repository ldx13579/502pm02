# 树莓派PICO自动播种机控制系统

基于树莓派PICO的自动播种机控制系统，使用C/C++开发，支持北斗GPS定位、步进电机控制、红外传感器检测和漏播补种功能。

## 功能特性

- **北斗GPS定位**: 接收NMEA 0183格式的定位数据，解析经纬度、速度、海拔等信息
- **步进电机控制**: 通过A4988驱动器控制播种盘旋转，支持16细分
- **智能播种逻辑**: 根据GPS速度和预设株距，实时计算脉冲数实现等距落种
- **红外漏播检测**: 双红外对射传感器检测种子下落，超时自动判定漏播
- **自动补种机制**: 连续两次漏播时触发补种信号，驱动辅助电机补偿
- **双核架构**: Core0处理GPS和播种逻辑，Core1处理传感器检测

## 硬件配置

### 引脚分配

| 功能模块       | 引脚号 | 说明                     |
|----------------|--------|--------------------------|
| GPS UART TX    | GP0    | 北斗模块TX连接PICO RX   |
| GPS UART RX    | GP1    | 北斗模块RX连接PICO TX   |
| 主电机STEP     | GP2    | A4988 STEP引脚          |
| 主电机DIR      | GP3    | A4988 DIR引脚           |
| 主电机ENABLE   | GP4    | A4988 ENABLE引脚        |
| 辅助电机STEP   | GP5    | 补种电机STEP            |
| 辅助电机DIR    | GP6    | 补种电机DIR             |
| 辅助电机ENABLE | GP7    | 补种电机ENABLE          |
| 左侧红外传感器 | GP8    | 红外对射接收端          |
| 右侧红外传感器 | GP9    | 红外对射接收端          |
| SD卡SCK        | GP10   | SPI时钟                 |
| SD卡MOSI       | GP11   | SPI数据输出             |
| SD卡MISO       | GP12   | SPI数据输入             |
| SD卡CS         | GP13   | SPI片选                 |
| 状态LED        | GP25   | 板载LED                 |

### 默认参数配置

- **默认行距**: 50.0 cm
- **默认株距**: 20.0 cm
- **步进电机每转步数**: 200步
- **细分数**: 16
- **播种盘齿数**: 12齿
- **漏播检测超时**: 500ms
- **连续漏播阈值**: 2次

## 项目结构

```
502pm02/
├── CMakeLists.txt          # CMake构建配置
├── README.md              # 项目说明文档
└── src/
    ├── main.c             # 主程序入口
    ├── config/
    │   ├── config.h       # 配置文件头文件
    │   └── config.c       # 配置文件实现
    ├── gps/
    │   ├── nmea_parser.h  # NMEA解析器头文件
    │   └── nmea_parser.c  # NMEA解析器实现
    ├── motor/
    │   ├── stepper.h      # 步进电机控制头文件
    │   └── stepper.c      # 步进电机控制实现
    ├── seeder/
    │   ├── seeder_logic.h # 播种逻辑头文件
    │   └── seeder_logic.c # 播种逻辑实现
    ├── sensor/
    │   ├── infrared.h     # 红外传感器头文件
    │   └── infrared.c     # 红外传感器实现
    └── storage/
        ├── sd_card.h      # SD卡存储头文件 (待实现)
        └── sd_card.c      # SD卡存储实现 (待实现)
```

## 软件架构

### 模块说明

1. **配置模块 (config)**: 管理系统参数，包括引脚定义、播种参数等
2. **GPS解析模块 (gps)**: 通过UART接收北斗模块数据，解析NMEA语句
3. **电机控制模块 (motor)**: 控制A4988驱动器，支持基础步进和加减速控制
4. **播种逻辑模块 (seeder)**: 核心控制逻辑，计算播种时机、处理漏播补种
5. **传感器模块 (sensor)**: 读取红外对射传感器，检测种子下落状态
6. **存储模块 (storage)**: SD卡数据存储（待实现）

### 核心算法

- **Haversine距离计算**: 用于计算两个GPS坐标点之间的距离
- **脉冲数计算**: 根据株距和播种盘参数计算每次播种所需的电机步数
- **速度同步**: 根据GPS速度动态调整电机转速，保持播种间距一致

## 编译说明

### 环境要求

- Raspberry Pi Pico SDK
- CMake 3.13+
- ARM GCC编译器
- Python 3.x

### 编译步骤

1. 设置Pico SDK路径环境变量:
```bash
export PICO_SDK_PATH=/path/to/pico-sdk
```

2. 创建构建目录:
```bash
mkdir build
cd build
```

3. 生成Makefile:
```bash
cmake ..
```

4. 编译项目:
```bash
make -j4
```

5. 烧录程序:
将生成的 `pico_seeder.uf2` 文件复制到Pico的UF2驱动器中

## 使用说明

### 系统启动

1. 连接所有硬件模块
2. 将Pico通过USB连接到电脑或电源
3. 系统自动初始化，等待GPS定位
4. 板载LED闪烁状态:
   - 慢闪 (1秒): 待机状态
   - 中闪 (500ms): GPS已定位，就绪状态
   - 快闪 (200ms): 播种中
   - 极快闪 (100ms): 错误状态

### 串口调试

系统通过USB CDC输出调试信息，波特率115200:

```
========================================
  Pico Automatic Seeder Controller
  Version: 1.0.0
========================================

[INIT] Initializing configuration...
[INIT] Configuration initialized
[INIT] Initializing GPS module...
[INIT] GPS module initialized
[INIT] Initializing stepper motors...
[INIT] Stepper motors initialized
[INIT] Initializing infrared sensors...
[INIT] Infrared sensors initialized
[INIT] Initializing seeder logic...
[INIT] Seeder logic initialized
[INIT] Starting core 1 for sensor processing...
[INIT] Core 1 started

[READY] System ready. Waiting for GPS fix...
```

### 状态输出

系统每2秒输出一次状态信息:

```
========== SYSTEM STATUS ==========
Time: 12345 ms
GPS Status: VALID
  Latitude:  39.904211
  Longitude: 116.407395
  Speed:     5.20 km/h
  Altitude:  43.50 m
  Satellites: 8

Seeder Status:
  Total Seeds:   156
  Missed Seeds:  3
  Replanted:     2
  Current Speed: 5.20 km/h

IR Sensors:
  Left:  Detections=153, Misses=3
  Right: Detections=154, Misses=2
====================================
```

## 扩展功能 (待实现)

### SD卡数据存储

- 记录播种位置、漏播位置
- 存储播种密度统计
- 生成CSV格式数据文件

### 可视化热图

- Python脚本生成播种热图
- 显示缺苗区域
- 支持导出为PNG图片

## 注意事项

1. **GPS定位**: 首次使用需要在开阔地带等待GPS定位，通常需要1-3分钟
2. **电机电源**: 步进电机需要独立电源供电，不能使用Pico的5V引脚
3. **传感器校准**: 红外传感器需要根据实际安装位置调整检测距离
4. **播种参数**: 根据不同作物和农艺要求调整行距和株距参数

## 许可证

本项目采用 MIT 许可证，详见 LICENSE 文件。

## 贡献

欢迎提交Issue和Pull Request来改进这个项目。
