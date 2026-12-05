# 27 赛季飞镖电控

齐臻工业大学的飞镖机器人代码，基于 26 赛季框架整理，已剥离步兵/英雄/哨兵等模板业务代码。

## 目录结构

```
Core/              CubeMX 生成的系统代码（时钟/外设/中断/FreeRTOS 配置）
Drivers/           STM32H7 HAL + CMSIS
Middlewares/       FreeRTOS + USB Device
USB_DEVICE/        USB CDC
User/
  Algorithm/       PID、数学、CRC、环形缓冲、斜坡等通用算法
  BSP/             CAN 收发、串口收发、定时、电源开关、USB 虚拟串口
  Hardware/        电机（达妙/灵足/大疆）、舵机、遥控、裁判系统、串口屏、蜂鸣器、LED、IMU
  Typedefine/      机器人参数（robot_param_dart.h）、电机/结构体定义
  Software/        业务逻辑（待添加）
debug/             Ozone / OpenOCD 调试配置
cmake/             工具链与 CubeMX 源文件列表
```

## 编译

```bash
cmake --preset Debug
cmake --build build -j24
```

产物：`build/27_Code.elf`、`.hex`、`.bin`。

VS Code 里直接运行默认构建任务（`Ctrl+Shift+B`）即可。

## 说明

- `DART` 业务逻辑尚未实现，`freertos.c` 中各任务体为空壳，按需填充。
- 新增代码目录时：CMake 自动 `GLOB_RECURSE User/*.c`，无需改 CMakeLists；
  若仍使用 Makefile 构建，需要在 `C_SOURCES` / `C_INCLUDES` 里手动加目录。
- 源码为 GBK 编码，编辑时请保持，避免中文注释乱码。