/** @file task_communication_rx.cpp
 * @brief USART10接收任务；循环/周期在Tasks，命令业务在System，拆帧在Module。
 */
#include "Tasks/sys_task.hpp"
#include "Tasks/conf_process.hpp"
#include "System/conf_system.hpp"
namespace my_engineer {
/**
 * @brief 运行最高优先级的串口接收任务。
 * @details argument未使用；首次启动双向DMA，此后每1ms处理缓存与业务有效期，并按绝对周期等待。函数不返回。
 */
void StartCommunicationRxTask(void *argument) {
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(COMM_TASK_PERIOD_MS);
    // 由最高优先级任务首先启动双向DMA。失败后传输模块在轮询中恢复UART。
    systemBoardLink.StartReceive(wake);
    for (;;) {
        systemBoardLink.ReceiveOnce();
        WaitTaskPeriod(wake, period);
    }
}
} // namespace my_engineer
