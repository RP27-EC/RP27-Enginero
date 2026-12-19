#ifndef CONF_INTERFACE_HPP
#define CONF_INTERFACE_HPP

#include "conf_common.hpp"
#include "inf_can.hpp"
#include "inf_uart.hpp"
#include "fdcan.h"
#include "usart.h"
#include "Gimbal/conf_gimbal.hpp"

namespace my_engineer {

/** @brief CAN1注册参数；HAL总线时序仍由CubeMX配置。 */
inline constexpr CInfCAN::SInfInitParam_CAN CAN1_PARAM = [] {
    CInfCAN::SInfInitParam_CAN p{};
    p.interfaceID = EInterfaceID::INF_CAN1; ///< 接口注册编号。
    p.halCanHandle = &hfdcan1; ///< 实际HAL句柄。
    return p;
}();

/** @brief CAN2注册参数；HAL总线时序仍由CubeMX配置。 */
inline constexpr CInfCAN::SInfInitParam_CAN CAN2_PARAM = [] {
    CInfCAN::SInfInitParam_CAN p{};
    p.interfaceID = EInterfaceID::INF_CAN2; ///< 接口注册编号。
    p.halCanHandle = &hfdcan2; ///< 实际HAL句柄。
    return p;
}();

/** @brief CAN3注册参数；HAL总线时序仍由CubeMX配置。 */
inline constexpr CInfCAN::SInfInitParam_CAN CAN3_PARAM = [] {
    CInfCAN::SInfInitParam_CAN p{};
    p.interfaceID = EInterfaceID::INF_CAN3; ///< 接口注册编号。
    p.halCanHandle = &hfdcan3; ///< 实际HAL句柄。
    return p;
}();

/** @brief UART10注册和DMA配置；波特率及引脚由CubeMX初始化。 */
inline constexpr CInfUART::SInfInitParam_Uart UART10_PARAM = [] {
    CInfUART::SInfInitParam_Uart p{};
    p.interfaceID = EInterfaceID::INF_UART10; ///< 接口注册编号。
    p.halUartHandle = &huart10; ///< 实际HAL句柄。
    p.useTxDma = true; ///< 是否启用DMA发送。
    p.txDmaQueueNum = 4; ///< DMA发送缓存份数；关闭发送DMA时不分配。
    p.txDmaBuffSize = 128; ///< 每份发送缓存字节数。
    p.useRxDma = true; ///< 启用DMA接收。
    p.rxDmaQueueNum = 4; ///< DMA接收缓存份数。
    p.rxDmaBuffSize = 128; ///< 每份接收缓存字节数。
    return p;
}();

/** @brief UART7注册和DMA配置；波特率及引脚由CubeMX初始化。 */
inline constexpr CInfUART::SInfInitParam_Uart UART7_PARAM = [] {
    CInfUART::SInfInitParam_Uart p{};
    p.interfaceID = EInterfaceID::INF_UART7; ///< 接口注册编号。
    p.halUartHandle = &huart7; ///< 实际HAL句柄。
    p.useTxDma = false; ///< 是否启用DMA发送。
    p.txDmaQueueNum = 4; ///< DMA发送缓存份数；关闭发送DMA时不分配。
    p.txDmaBuffSize = 128; ///< 每份发送缓存字节数。
    p.useRxDma = true; ///< 启用DMA接收。
    p.rxDmaQueueNum = 4; ///< DMA接收缓存份数。
    p.rxDmaBuffSize = ATOM_DMA_BYTES; ///< 每份接收缓存字节数。
    return p;
}();

/** @brief 按本文件参数注册CAN和UART接口；不启动DMA，任一初始化失败返回APP_ERROR。 */
EAppStatus InitAllInterface();

} // namespace my_engineer

#endif // CONF_INTERFACE_HPP