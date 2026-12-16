/** @file sys_task.hpp
 * @brief 各任务入口及绝对周期等待；业务处理通过System单周期接口完成。
 */
#ifndef SYS_TASK_HPP
#define SYS_TASK_HPP
#include "conf_common.hpp"
namespace my_engineer {
void StartCommunicationRxTask(void *argument);
void StartCommunicationTxTask(void *argument);
void StartGripperTask(void *argument);
inline void WaitTaskPeriod(TickType_t &wake, TickType_t period) {
    // 正常按上次唤醒时刻推进；超期时重建基准，避免高优先级任务连续补跑。
    if (xTaskDelayUntil(&wake, period) == pdFALSE) {
        vTaskDelay(period);
        wake = xTaskGetTickCount();
    }
}
} // namespace my_engineer
#endif
