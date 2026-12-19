/** @file task_gimbal.cpp @brief 1ms双云台任务；通信收发优先级仍高于所有机构任务。 */
#include "Tasks/sys_task.hpp"
#include "System/conf_system.hpp"
namespace my_engineer {
/** @brief 首次运行启动UART7并清输出，之后每1ms执行IMU解析和双云台协调；argument未使用，函数不返回。 */
void StartGimbalTask(void *argument) {
    (void)argument;TickType_t wake=xTaskGetTickCount();systemGimbal.Start();
    for(;;){systemGimbal.Update();WaitTaskPeriod(wake,pdMS_TO_TICKS(GIMBAL_PERIOD_MS));}
}
} // namespace my_engineer
