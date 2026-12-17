/** @file task_gripper.cpp
 * @brief 钩爪任务；System负责协议转换，Module负责机构单周期控制。
 */
#include "Tasks/sys_task.hpp"
#include "System/conf_system.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
/**
 * @brief 运行双钩爪的周期控制任务。
 * @details argument未使用；首次撤销可能残留的输出，周期读取钩爪唯一配置，调用systemGripper.Update并等待下一周期。函数不返回。
 */
void StartGripperTask(void *argument) {
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(gripperConfig.taskPeriodMs);
    systemGripper.Start(HAL_GetTick()); // 首次运行先清除电机可能残留的输出。
    for (;;) {
        systemGripper.Update(HAL_GetTick(), xTaskGetTickCount());
        WaitTaskPeriod(wake, period);
    }
}
} // namespace my_engineer
