/** @file conf_process.cpp
 * @brief 集中创建已确定的三个业务任务；任何创建失败均撤销本次已创建任务。
 */
#include "Tasks/conf_process.hpp"
#include "Tasks/sys_task.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
TaskHandle_t communicationRxTaskHandle = nullptr;
TaskHandle_t communicationTxTaskHandle = nullptr;
TaskHandle_t gripperTaskHandle = nullptr;
EAppStatus InitProcess() {
    if (communicationRxTaskHandle || communicationTxTaskHandle || gripperTaskHandle ||
        !pdMS_TO_TICKS(gripperConfig.taskPeriodMs)) return APP_ERROR;
    // 统一在启动调度器前创建，接收31先运行并启动UART，随后发送30和钩爪29。
    if (xTaskCreate(StartCommunicationRxTask, "CommunicationRx", COMM_RX_STACK_WORDS, nullptr,
                    COMM_RX_PRIORITY, &communicationRxTaskHandle) != pdPASS) return APP_ERROR;
    if (xTaskCreate(StartCommunicationTxTask, "CommunicationTx", COMM_TX_STACK_WORDS, nullptr,
                    COMM_TX_PRIORITY, &communicationTxTaskHandle) != pdPASS) {
        vTaskDelete(communicationRxTaskHandle); communicationRxTaskHandle = nullptr;
        return APP_ERROR;
    }
    if (xTaskCreate(StartGripperTask, "GripperTask", GRIPPER_TASK_STACK_WORDS, nullptr,
                    GRIPPER_TASK_PRIORITY, &gripperTaskHandle) != pdPASS) {
        vTaskDelete(communicationTxTaskHandle); communicationTxTaskHandle = nullptr;
        vTaskDelete(communicationRxTaskHandle); communicationRxTaskHandle = nullptr;
        return APP_ERROR;
    }
    return APP_OK;
}
} // namespace my_engineer
