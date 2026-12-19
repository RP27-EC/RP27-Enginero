/** @file conf_process.cpp
 * @brief 集中创建已确定的五个业务任务；任何创建失败均撤销本次已创建任务。
 */
#include "Tasks/conf_process.hpp"
#include "Tasks/sys_task.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
TaskHandle_t communicationRxTaskHandle = nullptr;
TaskHandle_t communicationTxTaskHandle = nullptr;
TaskHandle_t gripperTaskHandle = nullptr;
TaskHandle_t shootTaskHandle = nullptr;
TaskHandle_t gimbalTaskHandle = nullptr;
/**
 * @brief 集中创建五个业务任务。
 * @details 启动调度器前调用，按接收31、发送30、钩爪29、发射28、云台29创建；重复创建被拒绝，任一创建失败会删除本次已建立的任务。
 * @return 全部任务创建成功返回APP_OK，否则返回APP_ERROR。
 */
EAppStatus InitProcess() {
    if (communicationRxTaskHandle || communicationTxTaskHandle || gripperTaskHandle || shootTaskHandle || gimbalTaskHandle ||
        !pdMS_TO_TICKS(gripperConfig.taskPeriodMs)) return APP_ERROR;
    // 统一在启动调度器前创建，接收31先运行并启动UART，随后发送30、钩爪29、云台29和发射28。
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
    if (xTaskCreate(StartShootTask, "ShootTask", SHOOT_TASK_STACK_WORDS, nullptr,
                    SHOOT_TASK_PRIORITY, &shootTaskHandle) != pdPASS) {
        vTaskDelete(gripperTaskHandle); gripperTaskHandle = nullptr;
        vTaskDelete(communicationTxTaskHandle); communicationTxTaskHandle = nullptr;
        vTaskDelete(communicationRxTaskHandle); communicationRxTaskHandle = nullptr;
        return APP_ERROR;
    }
    if(xTaskCreate(StartGimbalTask,"GimbalTask",GIMBAL_TASK_STACK_WORDS,nullptr,GIMBAL_TASK_PRIORITY,&gimbalTaskHandle)!=pdPASS) {
        vTaskDelete(shootTaskHandle);shootTaskHandle=nullptr;
        vTaskDelete(gripperTaskHandle);gripperTaskHandle=nullptr;
        vTaskDelete(communicationTxTaskHandle);communicationTxTaskHandle=nullptr;
        vTaskDelete(communicationRxTaskHandle);communicationRxTaskHandle=nullptr;
        return APP_ERROR;
    }
    return APP_OK;
}
} // namespace my_engineer
