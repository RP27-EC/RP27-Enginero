/** @file conf_communication.cpp
 * @brief 绑定已注册USART10，集中设置有效期并创建通信收发任务。
 */
#include "conf_communication.hpp"

namespace my_engineer {
CCommunication boardCommunication;
namespace {
void StartReceive(void *) { boardCommunication.ReceiveTask(); }
void StartTransmit(void *) { boardCommunication.TransmitTask(); }
TaskHandle_t receiveHandle = nullptr, transmitHandle = nullptr;
}
EAppStatus InitCommunication() {
    if (receiveHandle || transmitHandle) return APP_ERROR;
    // 串口硬件与DMA由CubeMX及InitAllInterface配置，此处只按接口ID绑定。
    const auto found = InterfaceIDMap.find(EInterfaceID::INF_UART10);
    if (found == InterfaceIDMap.end() || found->second->interfaceType != CInfBase::EInfType::INF_UART)
        return APP_ERROR;
    // 业务层读取valid判断命令是否仍可用；通用反馈也按这组有效期报告包状态。
    CCommunication::SSettings settings{};
    settings.controlTimeout = pdMS_TO_TICKS(50);
    settings.refereeTimeout = pdMS_TO_TICKS(200);
    settings.linkTimeout = pdMS_TO_TICKS(100);
    if (boardCommunication.Init(*static_cast<CInfUART *>(found->second), settings) != APP_OK)
        return APP_ERROR;
    // 必须在vTaskStartScheduler之前调用，创建完成后接收任务先运行。
    if (xTaskCreate(StartReceive, "CommunicationRx", COMM_TASK_STACK_WORDS, nullptr,
                    COMM_RX_PRIORITY, &receiveHandle) != pdPASS) return APP_ERROR;
    if (xTaskCreate(StartTransmit, "CommunicationTx", COMM_TASK_STACK_WORDS, nullptr,
                    COMM_TX_PRIORITY, &transmitHandle) != pdPASS) {
        vTaskDelete(receiveHandle); receiveHandle = nullptr;
        return APP_ERROR;
    }
    return APP_OK;
}
} // namespace my_engineer
