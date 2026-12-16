/** @file task_communication_tx.cpp
 * @brief USART10发送任务；1ms绝对周期调度，分频和待发类型合并由System完成。
 */
#include "Tasks/sys_task.hpp"
#include "Tasks/conf_process.hpp"
#include "System/conf_system.hpp"
namespace my_engineer {
void StartCommunicationTxTask(void *argument) {
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    const TickType_t epoch = wake;
    const TickType_t period = pdMS_TO_TICKS(COMM_TASK_PERIOD_MS);
    for (;;) {
        // 按经过的实际调度时基分频，超期跳过旧周期，不连续补发旧反馈。
        systemBoardLink.TransmitOnce(uint32_t(TickType_t(xTaskGetTickCount() - epoch) / period));
        WaitTaskPeriod(wake, period);
    }
}
} // namespace my_engineer
