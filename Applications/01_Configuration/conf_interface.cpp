#include "conf_interface.hpp"
#include "inf_can.hpp"
#include "inf_uart.hpp"
#include "fdcan.h"
#include "usart.h"

namespace my_engineer {

EAppStatus InitAllInterface() {
    // CAN1
    static CInfCAN inf_can1;
    CInfCAN::SInfInitParam_CAN inf_can1_initparam{};
    inf_can1_initparam.interfaceID = EInterfaceID::INF_CAN1;
    inf_can1_initparam.halCanHandle = &hfdcan1;
    if (inf_can1.InitInterface(&inf_can1_initparam) != APP_OK) return APP_ERROR;

    // CAN2
    static CInfCAN inf_can2;
    CInfCAN::SInfInitParam_CAN inf_can2_initparam{};
    inf_can2_initparam.interfaceID = EInterfaceID::INF_CAN2;
    inf_can2_initparam.halCanHandle = &hfdcan2;
    if (inf_can2.InitInterface(&inf_can2_initparam) != APP_OK) return APP_ERROR;

    // CAN3
    static CInfCAN inf_can3;
    CInfCAN::SInfInitParam_CAN inf_can3_initparam{};
    inf_can3_initparam.interfaceID = EInterfaceID::INF_CAN3;
    inf_can3_initparam.halCanHandle = &hfdcan3;
    if (inf_can3.InitInterface(&inf_can3_initparam) != APP_OK) return APP_ERROR;

    // USART10：115200 / 8N1，DMA 收发队列各 4 个，每个 128 字节。
    static CInfUART inf_uart10;
    CInfUART::SInfInitParam_Uart inf_uart10_initparam{};
    inf_uart10_initparam.interfaceID = EInterfaceID::INF_UART10;
    inf_uart10_initparam.halUartHandle = &huart10;
    inf_uart10_initparam.useTxDma = true;
    inf_uart10_initparam.useRxDma = true;
    if (inf_uart10.InitInterface(&inf_uart10_initparam) != APP_OK) return APP_ERROR;

    return APP_OK;
}

} // namespace my_engineer