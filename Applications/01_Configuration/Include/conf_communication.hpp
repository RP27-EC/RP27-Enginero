/** @file conf_communication.hpp
 * @brief 通信对象、任务栈和优先级配置入口。
 */
#ifndef CONF_COMMUNICATION_HPP
#define CONF_COMMUNICATION_HPP
#include "mod_communication.hpp"
namespace my_engineer {
extern CCommunication boardCommunication;
// FreeRTOS任务优先级数值越大越高；31/30专供通信，其他任务使用0~29。
constexpr UBaseType_t COMM_RX_PRIORITY = configMAX_PRIORITIES - 1;
constexpr UBaseType_t COMM_TX_PRIORITY = configMAX_PRIORITIES - 2;
constexpr uint16_t COMM_TASK_STACK_WORDS = 768; ///< 每任务768个StackType_t，H723上为3072字节。
EAppStatus InitCommunication();
} // namespace my_engineer
#endif
