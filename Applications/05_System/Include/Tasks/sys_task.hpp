/** @file sys_task.hpp
 * @brief 各任务入口及绝对周期等待；业务处理通过System单周期接口完成。
 */
#ifndef SYS_TASK_HPP
#define SYS_TASK_HPP
#include "conf_common.hpp"
namespace my_engineer {
/**
 * @brief 运行最高优先级的串口接收任务。
 * @details argument未使用；首次启动双向DMA，此后每1ms处理缓存与业务有效期，并按绝对周期等待。函数不返回。
 */
void StartCommunicationRxTask(void *argument);
/**
 * @brief 运行串口反馈发送调度任务。
 * @details argument未使用；按1ms周期递增调度序号，由板间系统执行各包分频、忙时合并及DMA提交。函数不返回。
 */
void StartCommunicationTxTask(void *argument);
/**
 * @brief 运行双钩爪的周期控制任务。
 * @details argument未使用；首次撤销可能残留的输出，周期读取钩爪唯一配置，调用systemGripper.Update并等待下一周期。函数不返回。
 */
void StartGripperTask(void *argument);
/**
 * @brief 运行发射系统的1ms任务循环。
 * @details argument未使用；先建立零输出和触发基准，再调用systemShoot.Update，使用绝对周期等待，超期时重建时基。函数不返回。
 */
void StartShootTask(void *argument);
/** @brief UART7 IMU解析与双云台1ms任务，优先级29；单次启动DMA，循环不返回。 */
void StartGimbalTask(void *argument);
/**
 * @brief 等待任务的下一个绝对周期。
 * @details wake为上次唤醒基准，period单位tick；若已错过本周期则额外等待一个周期并重建基准，避免高优先级任务连续补跑。
 */
inline void WaitTaskPeriod(TickType_t &wake, TickType_t period) {
    // 正常按上次唤醒时刻推进；超期时重建基准，避免高优先级任务连续补跑。
    if (xTaskDelayUntil(&wake, period) == pdFALSE) {
        vTaskDelay(period);
        wake = xTaskGetTickCount();
    }
}
} // namespace my_engineer
#endif
