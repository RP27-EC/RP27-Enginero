/** @file conf_process.hpp
 * @brief 已确定任务的统一调度配置：优先级、栈深度、通信周期和任务句柄。
 */
#ifndef CONF_PROCESS_HPP
#define CONF_PROCESS_HPP
#include "conf_common.hpp"
namespace my_engineer {
constexpr UBaseType_t COMM_RX_PRIORITY = configMAX_PRIORITIES - 1; ///< 接收优先级31，最高业务优先级。
constexpr UBaseType_t COMM_TX_PRIORITY = configMAX_PRIORITIES - 2; ///< 发送优先级30，低于接收、高于其它业务。
constexpr UBaseType_t GRIPPER_TASK_PRIORITY = configMAX_PRIORITIES - 3; ///< 钩爪优先级29，低于通信收发。
constexpr uint16_t COMM_RX_STACK_WORDS = 768; ///< 接收任务栈，StackType_t字数；H723为3072byte。
constexpr uint16_t COMM_TX_STACK_WORDS = 768; ///< 发送任务栈，StackType_t字数；H723为3072byte。
constexpr uint16_t GRIPPER_TASK_STACK_WORDS = 768; ///< 钩爪任务栈，StackType_t字数；H723为3072byte。
constexpr uint32_t COMM_TASK_PERIOD_MS = 1; ///< 通信收发调度周期，ms；分频参数按1ms基准配置。
static_assert(COMM_RX_PRIORITY > COMM_TX_PRIORITY && COMM_TX_PRIORITY > GRIPPER_TASK_PRIORITY,
              "Communication RX > TX > gripper priority required");
static_assert(configTICK_RATE_HZ == 1000 && COMM_TASK_PERIOD_MS == 1,
              "Communication scheduling requires a 1ms tick and period");
extern TaskHandle_t communicationRxTaskHandle; ///< 由InitProcess创建，供RTOS调试观察。
extern TaskHandle_t communicationTxTaskHandle;
extern TaskHandle_t gripperTaskHandle;
EAppStatus InitProcess(); ///< 所有模块和系统初始化完成后、调度器启动前调用。
} // namespace my_engineer
#endif
