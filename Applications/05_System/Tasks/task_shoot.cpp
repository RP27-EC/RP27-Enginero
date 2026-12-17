/** @file task_shoot.cpp @brief 发射1ms任务，优先级低于通信和钩爪；只调用System单周期接口。 */
#include "Tasks/sys_task.hpp"
#include "System/conf_system.hpp"
#include "Shoot/conf_shoot.hpp"
namespace my_engineer {
/**
 * @brief 运行发射系统的1ms任务循环。
 * @details argument未使用；先建立零输出和触发基准，再调用systemShoot.Update，使用绝对周期等待，超期时重建时基。函数不返回。
 */
void StartShootTask(void *argument) {
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(SHOOT_CONTROL_PERIOD_MS);
    systemShoot.Start();
    for (;;) {
        systemShoot.Update(HAL_GetTick(), xTaskGetTickCount());
        WaitTaskPeriod(wake, period);
    }
}
} // namespace my_engineer
