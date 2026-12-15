#ifndef CONFIGURATION_HPP
#define CONFIGURATION_HPP

#include "conf_common.hpp"

namespace my_engineer {

// Physical interfaces only; device bindings belong to the future application.
enum class EInterfaceID {
    INF_NULL = -1,
    INF_UART5 = 0,
    INF_UART1,
    INF_UART2,
    INF_UART3,
    INF_UART7,
    INF_UART10,
    INF_USB_CDC,
    INF_CAN1,
    INF_CAN2,
    INF_CAN3,
    INF_SPI2,
    INF_SPI6,
};

enum class EDeviceID {
    DEV_NULL = -1,
    // Add unique device IDs when creating application device instances.
};

enum class EAlgoID {
    ALGO_NULL = -1,
    ALGO_IMU_AVE = 0,
    ALGO_KF,
    ALGO_IMU_EKF,
};


} // namespace my_engineer

#endif // CONFIGURATION_HPP
