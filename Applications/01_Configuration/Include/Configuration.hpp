#ifndef CONFIGURATION_HPP
#define CONFIGURATION_HPP

#include "conf_common.hpp"

namespace my_engineer {

// Interface and device IDs; hardware binding parameters are in conf_device.hpp.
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
    DEV_FRIC_MTR_L = 0,          ///< 左摩擦轮 M3508
    DEV_FRIC_MTR_R,              ///< 右摩擦轮 M3508
    DEV_GIMBAL_MTR_VISUAL_YAW,    ///< 图传 Yaw DM3510
    DEV_GIMBAL_MTR_VISUAL_PITCH,  ///< 图传 Pitch M2006
    DEV_GIMBAL_MTR_SHOOTL_YAW,    ///< 发射 Yaw DM4310
    DEV_GIMBAL_MTR_SHOOTL_PITCH,  ///< 发射 Pitch DM4340P
    DEV_GRIPPER_MTR_L,           ///< 左夹爪 DM4340P
    DEV_GRIPPER_MTR_R,           ///< 右夹爪 DM4340P
    DEV_ATOM_IMU,                ///< UART7外置ATOM姿态设备
    DEV_DIAL_MTR,                ///< 拨盘 M3508
};

enum class EAlgoID {
    ALGO_NULL = -1,
    ALGO_IMU_AVE = 0,
    ALGO_KF,
    ALGO_IMU_EKF,
};


} // namespace my_engineer

#endif // CONFIGURATION_HPP
