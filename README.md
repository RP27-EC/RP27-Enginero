# 27_Enginero_Gimbal 底层模板

从 `Engineer-2026_Engineer_Final` 移植，默认硬件仍是 DM-MC02（STM32H723VGT6）。原模板的全部文件夹结构已保留；删除业务文件后，相应目录留空。原工程未修改。

## 保留内容

| 原目录 | 当前内容 |
| --- | --- |
| `Applications/00_Algorithm` | PID、滤波、IMU 姿态估计、矩阵、运动学、重力补偿、功率控制和轨迹规划算法 |
| `Applications/01_Configuration` | 仅保留驱动和算法依赖的 `Configuration.hpp`、`conf_common.hpp` 公共类型，不包含设备绑定、控制参数或任务创建 |
| `Applications/02_Interface` | CAN、UART、SPI、USB CDC 接口封装 |
| `Applications/03_Device` | 电机、BMI088、DR16、舵机、蜂鸣器及原有非 ESP32 通信协议驱动 |
| `Applications/04_Module`、`05_System`、`Module_LHK` | 文件已清空，原有子目录保留 |
| `Drivers` | CMSIS/CMSIS-DSP、STM32H7 HAL 和 BMI08x 底层库 |
| `Middlewares` | FreeRTOS 和 SEGGER RTT |
| `Targets/DM-MC02-keil` | 当前构建使用的 CubeMX `.ioc`、时钟、GPIO、外设、中断、USB、启动和链接配置 |
| `Utilities` | STM32H723 SVD 和 CMSIS-DAP OpenOCD 配置 |

ESP32 驱动、系统链路、打印转发及上位机脚本已移除。旧设备实例、CAN 发送节点绑定、整车流程和控制任务已移除；原工程生成的 Makefile、构建产物、IDE 个人配置不再沿用，其目录保留。Keil 工程已重新接入当前源文件。`Targets/DM-MC02` 目录结构保留，当前构建只使用原默认目标 `DM-MC02-keil`。

## 启动行为

入口是 `Targets/DM-MC02-keil/BSP/startup.cpp`。启动顺序为 Cache、HAL、系统时钟、原工程已启用的外设、RTT，最后启动 FreeRTOS 调度器。没有创建设备实例或业务任务，仅运行内核的空闲任务和定时器服务任务。

保留原来的引脚、电平和外设参数。IWDG、CRC、OCTOSPI2、USART2、USART3 的配置文件仍在，沿用原入口的未初始化状态。CAN 接口封装和电机驱动不会自动初始化或发送控制帧，PWM 也不会由业务代码启动。

设备基类提供 `Update()`、`Heartbeat()`，接口基类提供 `Heartbeat()`，滤波器基类提供 `Update()`。后续接入应用时，由调用方安排周期。BMI088 驱动自己的初始化任务保留，改为直接使用 FreeRTOS API；当前入口不会调用它。

新增设备时，在 `Configuration.hpp` 中补充唯一的 `EDeviceID`，再显式创建和初始化接口、设备。算法中的默认参数沿用原实现，实际使用时需按新机构设置。

## Keil 入口

直接打开 `Targets/DM-MC02-keil/MDK-ARM/DM-MC02.uvprojx`。编译目标是 `27_Enginero_Gimbal`。

工程使用本机已有的 Keil 5.24a、Arm Compiler 6.7 和 `Keil.STM32H7xx_DFP.3.1.1`。C 文件按 C11 编译，C++ 文件使用 `-std=c++1z`，支持现有算法使用的 C++17 特性。Arm Compiler 6.7 不支持本库的 float16 实现，因此 Keil 定义了 `DISABLEFLOAT16`；float32/float64 算法保留，源文件不删。

Keil 使用工程内的 CMSIS、HAL、FreeRTOS 和 BMI08x 源文件，应用侧的 39 个驱动、接口及算法源文件与 CMake 一致。配置层只保留公共头文件，业务层分组保留为空组。新增源文件后，CMake 会自动收集六层目录中的 `.c/.cpp`；Keil 需要在对应分组中添加文件。

Keil 启动文件是 `MDK-ARM/startup_stm32h723xx.s`，链接配置是同目录的 `firmware.sct`。两套构建均使用 1 MB Flash、320 KB AXI SRAM，初始主栈地址为 `0x24050000`。主栈预留 `0x400` 字节，C/C++ 堆预留 `0x200` 字节；FreeRTOS 堆配置在 `BSP/FreeRTOSConfig.h`，与 C/C++ 堆分开。

编译后生成：

```text
Targets/DM-MC02-keil/MDK-ARM/DM-MC02/FIRMWARE.axf
Targets/DM-MC02-keil/MDK-ARM/DM-MC02/FIRMWARE.hex
Targets/DM-MC02-keil/MDK-ARM/DM-MC02/FIRMWARE.bin
```

BIN 由 Keil 的 After Build 命令自动导出。Keil 专用的 `Semihosting.c` 关闭半主机依赖；GCC 使用原 `Core/Src/syscalls.c`、`sysmem.c` 和 GCC 启动文件，两套入口最终调用同一个 `BSP/startup.cpp` 中的 `main()`。

## CMake 入口

仅使用根目录 `CMakeLists.txt` 和一个构建目录 `cmake-build-debug/`。将 ARM GNU Toolchain、CMake 和 Ninja 加入 PATH，在根目录执行：

```powershell
cmake -S . -B cmake-build-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-debug --parallel 8
```

产物均位于 `cmake-build-debug/`，包括 `FIRMWARE.elf`、`FIRMWARE.hex`、`FIRMWARE.bin`。CLion 可直接打开根目录 `CMakeLists.txt`，使用 Debug 配置和 `cmake-build-debug` 构建目录。

CMake 保留原来的 `00_Algorithm` 至 `05_System` 六层目录，支持 C11/C++17。两套工程均已补齐已启用 CRC 外设依赖的 `stm32h7xx_hal_crc_ex.c`。

CubeMX 配置文件为 `Targets/DM-MC02-keil/DM-MC02.ioc`。当前 `Core/Src/main.c` 只保留时钟和 HAL 回调，`main()` 位于 BSP；重新生成代码后需检查是否新增了重复的 `main()`，并保留这套启动方式。

## 验证结果

Keil 工程已完整编译，0 错误、2 条链接器告警（L6439W、L6776W，涉及旧版工具链的 C++ 异常辅助符号及调试帧）。AXF、HEX、BIN 均已生成。

ARM GCC 14.3.1 的 CMake Debug 构建已编译和链接通过。原算法、驱动的未使用变量等告警及链接器 RWX 段告警仍在。两套固件向量表的初始主栈地址均为 `0x24050000`。未烧录或进行硬件验证。