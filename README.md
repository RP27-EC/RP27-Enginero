# 27_Enginero_Gimbal 底层模板

从 `Engineer-2026_Engineer_Final` 移植，默认硬件仍是 DM-MC02（STM32H723VGT6）。原模板的全部文件夹结构已保留；删除业务文件后，相应目录留空。原工程未修改。

## 保留内容

| 原目录 | 当前内容 |
| --- | --- |
| `Applications/00_Algorithm` | PID、滤波、IMU 姿态估计、矩阵、运动学、重力补偿、功率控制和轨迹规划算法 |
| `Applications/01_Configuration` | 接口/设备注册、通信与钩爪参数、系统连接及统一任务创建 |
| `Applications/02_Interface` | CAN、UART、SPI、USB CDC 接口封装 |
| `Applications/03_Device` | 电机、BMI088、DR16、舵机、蜂鸣器及原有非 ESP32 通信协议驱动 |
| `Applications/04_Module` | 串口传输/协议编解码、独立钩爪机构控制 |
| `Applications/05_System` | 板间通信与钩爪系统协调、三个Tasks任务入口；原有空子目录保留 |
| `Drivers` | CMSIS/CMSIS-DSP、STM32H7 HAL 和 BMI08x 底层库 |
| `Middlewares` | FreeRTOS 和 SEGGER RTT |
| `Targets/DM-MC02-keil` | 当前构建使用的 CubeMX `.ioc`、时钟、GPIO、外设、中断、USB、启动和链接配置 |
| `Utilities` | STM32H723 SVD 和 CMSIS-DAP OpenOCD 配置 |

ESP32 驱动、系统链路、打印转发及上位机脚本已移除。旧整车设备实例、CAN 发送节点绑定、整车流程和控制任务已移除；当前已按本工程设备清单新增九个电机实例；原工程生成的 Makefile、构建产物、IDE 个人配置不再沿用，其目录保留。Keil 工程已重新接入当前源文件。`Targets/DM-MC02` 目录结构保留，当前构建只使用原默认目标 `DM-MC02-keil`。

## 启动行为

入口是 `Targets/DM-MC02-keil/BSP/startup.cpp`。启动顺序为 Cache、HAL、系统时钟、原工程已启用的外设、RTT，然后注册 CAN1/CAN2/CAN3、USART10、UART7、九个电机和ATOM设备，初始化通信、钩爪、发射及双云台模块，连接System，由`InitProcess()`创建通信接收/发送、钩爪、发射和云台五个任务，最后启动FreeRTOS调度器。任务优先级分别31/30/29/28/29，默认周期均1ms。

保留原来的引脚、电平和外设参数。IWDG、CRC、OCTOSPI2、USART2、USART3 的配置文件仍在，沿用原入口的未初始化状态。发射配置启动CAN1，双云台配置启动CAN2；钩爪配置启动两台钩爪绑定的CAN3，USART10由最高优先级接收任务启动DMA。上电钩爪保持禁用，收到有效0x03使能后才等待反馈、归位并执行请求，其余已注册电机不由钩爪模块使能；PWM未由业务代码启动。

设备基类提供 `Update()`、`Heartbeat()`，接口基类提供 `Heartbeat()`，滤波器基类提供 `Update()`。后续接入应用时，由调用方安排周期。BMI088 驱动自己的初始化任务保留，改为直接使用 FreeRTOS API；当前入口不会调用它。

新增设备时，在 `Configuration.hpp` 中补充唯一的 `EDeviceID`，再显式创建和初始化接口、设备。算法中的默认参数沿用原实现，实际使用时需按新机构设置。

## 当前设备配置

三路 CAN 和 USART10 在 `Applications/01_Configuration/conf_interface.cpp` 注册。USART10 绑定 `INF_UART10` / `huart10`，沿用 HAL 的 115200、8N1；DMA收发队列各4个，每个128字节；通信接收任务启动传输，板间协议由Communication模块编解码，业务有效期和反馈发送策略由System处理。九个电机在同层的 `conf_device.cpp` 逐个声明和初始化，`Include/conf_device.hpp` 集中配置CAN、ID和MIT量程并导出实例；设备 ID 位于 `Include/Configuration.hpp`。

CAN 和 ID 先按模板配置，当前分配如下，后续按接线修改：

| 实例 | 型号 | CAN | DJI ID / MIT 控制发送 ID | 反馈接收 ID |
| --- | --- | --- | --- | --- |
| `fricMotor_L` | RM M3508 | CAN1 | ID 1 | `0x201` |
| `fricMotor_R` | RM M3508 | CAN1 | ID 2 | `0x202` |
| `dialMotor` | RM M3508 | CAN1 | ID 4 | `0x204` |
| `gimbalMotor_Visualyaw` | DM3510 MIT | CAN2 | `0x01` | `0x11` |
| `gimbalMotor_Visualpitch` | RM M2006 | CAN2 | ID 3 | `0x203` |
| `gimbalMotor_Shootlyaw` | DM4310 MIT | CAN2 | `0x02` | `0x12` |
| `gimbalMotor_Shootlpitch` | DM4340P MIT | CAN2 | `0x03` | `0x13` |
| `gripperMotor_L` | DM4340P MIT | CAN3 | `0x04` | `0x14` |
| `gripperMotor_R` | DM4340P MIT | CAN3 | `0x05` | `0x15` |

本驱动的 `MasterID` 对应反馈接收 ID，`SlaveID` 对应控制发送 ID。这里的 ID 只供模板注册使用，没有向电机写入任何配置。

MIT 默认映射值按 `(PMAX rad, VMAX rad/s, TMAX N·m)` 填入：DM3510 为 `(12.5, 280, 1)`，DM4310 为 `(12.5, 30, 10)`，DM4340P 为 `(12.5, 8, 28)`。DM3510 沿用原模板同型号量程；DM4310 与 DM4340P 参考 [Seeed 达妙系列默认参数表](https://wiki.seeedstudio.com/cn/damiao_series/#规格参数)。这些值是协议映射范围，实机使用前应与电调参数一致。

CubeMX 新增的 `Targets/DM-MC02-keil/Middlewares/Third_Party/FreeRTOS` 文件、`Core/Src/freertos.c` 和 `Core/Inc/FreeRTOSConfig.h` 已删除，目录保留；对应 CubeMX RTOS 生成项和 Keil 引用已清理。继续使用根目录的 `Middlewares/FreeRTOS-Kernel` 及 `BSP/FreeRTOSConfig.h`。CubeMX 重复加入的 HAL/USB 编译项也已移除，保留生成文件及其他外设配置。

## Keil 入口

直接打开 `Targets/DM-MC02-keil/MDK-ARM/DM-MC02.uvprojx`。当前编译目标是 `DM-MC02`。

工程使用本机已有的 Keil 5.24a、Arm Compiler 6.7 和 `Keil.STM32H7xx_DFP.3.1.1`。C 文件按 C11 编译，C++ 文件使用 `-std=c++1z`，支持现有算法使用的 C++17 特性。Arm Compiler 6.7 不支持本库的 float16 实现，因此 Keil 定义了 `DISABLEFLOAT16`；float32/float64 算法保留，源文件不删。

Keil 使用工程内的 CMSIS、HAL、FreeRTOS 和 BMI08x 源文件，应用侧的驱动、接口、算法及设备配置源文件与 CMake 一致。已接入通信、钩爪和发射业务分组。新增源文件后，CMake 会自动收集六层目录中的 `.c/.cpp`；Keil 需要在对应分组中添加文件。

Keil 启动文件是 `MDK-ARM/startup_stm32h723xx.s`，链接配置是同目录的 `firmware.sct`。两套构建均使用 1 MB Flash、320 KB AXI SRAM，初始主栈地址为 `0x24050000`。主栈预留 `0x400` 字节，C/C++ 堆预留 `0x4000` 字节（16 KiB，用于设备注册表和 CAN 缓冲区）；FreeRTOS 堆配置在 `BSP/FreeRTOSConfig.h`，与 C/C++ 堆分开。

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
## 当前分层与头文件

Configuration负责参数与对象绑定，Module负责协议/机构单周期处理，System负责命令交接与反馈转换，Tasks保存完整任务循环。头文件归入各层`Include`：配置按`Communication/Chassis/Shoot/System/Tasks`，模块按`Communication/Chassis/Shoot`，系统按`Board_Link/Core/Tasks`分类，源码使用带子目录前缀的引用。

钩爪调参入口为`Applications/01_Configuration/Include/Chassis/conf_gripper.hpp`；通信有效期、发送分频及相位在`conf_communication.hpp`；优先级、栈与通信周期在`Include/Tasks/conf_process.hpp`。电机CAN/ID和MIT量程在`Include/conf_device.hpp`，接口绑定和DMA缓存参数在`Include/conf_interface.hpp`。所有调参默认值统一写在对应配置头文件，`.cpp`仅保留参数实例、校验和初始化；任务创建只在`conf_process.cpp`进行。


## 发射与观察配置

发射使用 `fricMotor_L`、`fricMotor_R` 和 `dialMotor`，USART10控制及反馈，默认摩擦轮4000 rpm、仅单发、拨盘直接双环PID位控并保留弹速统计。拨盘堵转立即零电流，下一次有效发射上升沿从当前位置恢复。新单发要求主板剩余热量严格大于config门槛（默认100），本板不补算冷却或预扣热量。调参在 `Applications/01_Configuration/Include/Shoot/conf_shoot.hpp`，回退等位置参数直接填输出轴角度°。详细流程见 [发射模块使用说明](Applications/04_Module/Shoot/发射模块使用说明.md)。

本地观察文件为 `27_Enginero_Gimbal_观察_MemRW3.json`，不加入Git。它由Keil构建后的 `Utilities/generate_memrw_watch.py` 从对应AXF重新提取地址、类型及大小，包含发射、钩爪、通信和调参分组。JSON使用SWD 5000 kHz、表格默认2 Hz，构建产物变化后应使用新生成文件。

## 双云台与外部姿态

UART7接ATOM标准64B数据流，PE7接收、PE8发送，2M/8N1；USART10板间通信保持115200。图传2006减速比36:1，正向顶限位后回退90°建立零位。两套云台共用目标，各自控制，图传在IMU有效且陀螺仪模式时跟随实际朝向，必要姿态/机械反馈失效后平滑降级到主板机械目标。参数和函数说明见 [双云台使用说明](Applications/04_Module/Gimbal/双云台使用说明.md)。
