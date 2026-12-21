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
constexpr UBaseType_t SHOOT_TASK_PRIORITY = configMAX_PRIORITIES - 4; ///< 发射优先级28，低于接收31、发送30、钩爪29。
constexpr UBaseType_t GIMBAL_TASK_PRIORITY = configMAX_PRIORITIES - 3; ///< 云台29，与钩爪同级，低于串口接收31和发送30。
constexpr uint16_t GIMBAL_TASK_STACK_WORDS = 1536; ///< 云台任务栈1536字=6144byte，包含姿态矩阵与参数快照。
constexpr uint16_t SHOOT_TASK_STACK_WORDS = 1024; ///< 发射任务栈，StackType_t字数；H723为4096byte，包含双环PID、统计和参数快照。
constexpr uint16_t COMM_RX_STACK_WORDS = 768; ///< 接收任务栈，StackType_t字数；H723为3072byte。
constexpr uint16_t COMM_TX_STACK_WORDS = 768; ///< 发送任务栈，StackType_t字数；H723为3072byte。
constexpr uint16_t GRIPPER_TASK_STACK_WORDS = 768; ///< 钩爪任务栈，StackType_t字数；H723为3072byte。
constexpr uint32_t COMM_TASK_PERIOD_MS = 1; ///< 通信收发调度周期，ms；分频参数按1ms基准配置。
static_assert(COMM_RX_PRIORITY > COMM_TX_PRIORITY && COMM_TX_PRIORITY > GRIPPER_TASK_PRIORITY && GRIPPER_TASK_PRIORITY > SHOOT_TASK_PRIORITY,
              "Communication RX > TX > gripper priority required");
static_assert(configTICK_RATE_HZ == 1000 && COMM_TASK_PERIOD_MS == 1,
              "Communication scheduling requires a 1ms tick and period");
extern TaskHandle_t communicationRxTaskHandle; ///< 由InitProcess创建，供RTOS调试观察。
extern TaskHandle_t communicationTxTaskHandle;
extern TaskHandle_t gripperTaskHandle;
extern TaskHandle_t shootTaskHandle;
extern TaskHandle_t gimbalTaskHandle;
/**
 * @brief 集中创建五个业务任务。
 * @details 启动调度器前调用，按接收31、发送30、钩爪29、发射28、云台29创建；重复创建被拒绝，任一创建失败会删除本次已建立的任务。
 * @return 全部任务创建成功返回APP_OK，否则返回APP_ERROR。
 */
EAppStatus InitProcess(); ///< 所有模块和系统初始化完成后、调度器启动前调用。
} // namespace my_engineer
#endif
