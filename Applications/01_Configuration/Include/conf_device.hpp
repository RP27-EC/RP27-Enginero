#ifndef CONF_DEVICE_HPP
#define CONF_DEVICE_HPP

#include "mtr/motor.hpp"

namespace my_engineer {

extern CDevMtrM3508 fricMotor_L;
extern CDevMtrM3508 fricMotor_R;
extern CDevMtrM3508 dialMotor;
extern CDevMtrDM_MIT gimbalMotor_Visualyaw;
extern CDevMtrM2006 gimbalMotor_Visualpitch;
extern CDevMtrDM_MIT gimbalMotor_Shootlyaw;
extern CDevMtrDM_MIT gimbalMotor_Shootlpitch;
extern CDevMtrDM_MIT gripperMotor_L;
extern CDevMtrDM_MIT gripperMotor_R;

// CAN/ID与MIT量程集中在下方；MasterID为反馈ID，SlaveID为发送ID。
// 左摩擦轮：RM M3508，CAN1，DJI ID 1。
inline constexpr CDevMtrM3508::SMtrInitParam_M3508 fricMotor_L_initparam = [] {
    CDevMtrM3508::SMtrInitParam_M3508 p{};
    p.deviceID = EDeviceID::DEV_FRIC_MTR_L; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN1; ///< 电机所在CAN接口。
    p.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_1; ///< DJI电机ID。
    return p;
}();

// 右摩擦轮：RM M3508，CAN1，DJI ID 2。
inline constexpr CDevMtrM3508::SMtrInitParam_M3508 fricMotor_R_initparam = [] {
    CDevMtrM3508::SMtrInitParam_M3508 p{};
    p.deviceID = EDeviceID::DEV_FRIC_MTR_R; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN1; ///< 电机所在CAN接口。
    p.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_2; ///< DJI电机ID。
    return p;
}();

// 拨盘：RM M3508，CAN1，DJI ID 4。
inline constexpr CDevMtrM3508::SMtrInitParam_M3508 dialMotor_initparam = [] {
    CDevMtrM3508::SMtrInitParam_M3508 p{};
    p.deviceID = EDeviceID::DEV_DIAL_MTR; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN1; ///< 电机所在CAN接口。
    p.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_4; ///< DJI电机ID。
    return p;
}();

// 图传 Yaw：DM3510，MIT 模式。
inline constexpr CDevMtrDM_MIT::SMtrInitParam_DM_MIT gimbalMotor_Visualyaw_initparam = [] {
    CDevMtrDM_MIT::SMtrInitParam_DM_MIT p{};
    p.deviceID = EDeviceID::DEV_GIMBAL_MTR_VISUAL_YAW; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN2; ///< 电机所在CAN接口。
    p.MasterID = 0x11; // 反馈 ID
    p.SlaveID = 0x01;  // 控制 ID
    p.Q_MAX = 12.5f; ///< MIT位置量程，rad；须与电机设置一致。
    p.DQ_MAX = 280.0f; ///< MIT速度量程，rad/s；须与电机设置一致。
    p.TAU_MAX = 1.0f; ///< MIT扭矩量程，N·m；须与电机设置一致。
    return p;
}();
inline constexpr auto gimbalMotor_Visualyaw_motorType = CDevMtr::EMotorType::MTR_DM3510; ///< 电机型号，仅用于设备类型标识。

// 图传 Pitch：RM M2006，CAN2，DJI ID 3。
inline constexpr CDevMtrM2006::SMtrInitParam_M2006 gimbalMotor_Visualpitch_initparam = [] {
    CDevMtrM2006::SMtrInitParam_M2006 p{};
    p.deviceID = EDeviceID::DEV_GIMBAL_MTR_VISUAL_PITCH; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN2; ///< 电机所在CAN接口。
    p.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_3; ///< DJI电机ID。
    return p;
}();

// 发射 Yaw：DM4310，MIT 模式。
inline constexpr CDevMtrDM_MIT::SMtrInitParam_DM_MIT gimbalMotor_Shootlyaw_initparam = [] {
    CDevMtrDM_MIT::SMtrInitParam_DM_MIT p{};
    p.deviceID = EDeviceID::DEV_GIMBAL_MTR_SHOOTL_YAW; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN2; ///< 电机所在CAN接口。
    p.MasterID = 0x12; // 反馈 ID
    p.SlaveID = 0x02;  // 控制 ID
    p.Q_MAX = 12.5f; ///< MIT位置量程，rad；须与电机设置一致。
    p.DQ_MAX = 30.0f; ///< MIT速度量程，rad/s；须与电机设置一致。
    p.TAU_MAX = 10.0f; ///< MIT扭矩量程，N·m；须与电机设置一致。
    return p;
}();
inline constexpr auto gimbalMotor_Shootlyaw_motorType = CDevMtr::EMotorType::MTR_DM4310; ///< 电机型号，仅用于设备类型标识。

// 发射 Pitch：DM4340P，MIT 模式。
inline constexpr CDevMtrDM_MIT::SMtrInitParam_DM_MIT gimbalMotor_Shootlpitch_initparam = [] {
    CDevMtrDM_MIT::SMtrInitParam_DM_MIT p{};
    p.deviceID = EDeviceID::DEV_GIMBAL_MTR_SHOOTL_PITCH; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN2; ///< 电机所在CAN接口。
    p.MasterID = 0x13; // 反馈 ID
    p.SlaveID = 0x03;  // 控制 ID
    p.Q_MAX = 12.5f; ///< MIT位置量程，rad；须与电机设置一致。
    p.DQ_MAX = 8.0f; ///< MIT速度量程，rad/s；须与电机设置一致。
    p.TAU_MAX = 28.0f; ///< MIT扭矩量程，N·m；须与电机设置一致。
    return p;
}();
inline constexpr auto gimbalMotor_Shootlpitch_motorType = CDevMtr::EMotorType::MTR_DM4340P; ///< 电机型号，仅用于设备类型标识。

// 左勾爪：DM4340P，MIT 模式。
inline constexpr CDevMtrDM_MIT::SMtrInitParam_DM_MIT gripperMotor_L_initparam = [] {
    CDevMtrDM_MIT::SMtrInitParam_DM_MIT p{};
    p.deviceID = EDeviceID::DEV_GRIPPER_MTR_L; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN3; ///< 电机所在CAN接口。
    p.MasterID = 0x14; // 反馈 ID
    p.SlaveID = 0x04;  // 控制 ID
    p.Q_MAX = 12.5f; ///< MIT位置量程，rad；须与电机设置一致。
    p.DQ_MAX = 8.0f; ///< MIT速度量程，rad/s；须与电机设置一致。
    p.TAU_MAX = 28.0f; ///< MIT扭矩量程，N·m；须与电机设置一致。
    return p;
}();
inline constexpr auto gripperMotor_L_motorType = CDevMtr::EMotorType::MTR_DM4340P; ///< 电机型号，仅用于设备类型标识。

// 右勾爪：DM4340P，MIT 模式。
inline constexpr CDevMtrDM_MIT::SMtrInitParam_DM_MIT gripperMotor_R_initparam = [] {
    CDevMtrDM_MIT::SMtrInitParam_DM_MIT p{};
    p.deviceID = EDeviceID::DEV_GRIPPER_MTR_R; ///< 设备注册编号。
    p.interfaceID = EInterfaceID::INF_CAN3; ///< 电机所在CAN接口。
    p.MasterID = 0x15; // 反馈 ID
    p.SlaveID = 0x05;  // 控制 ID
    p.Q_MAX = 12.5f; ///< MIT位置量程，rad；须与电机设置一致。
    p.DQ_MAX = 8.0f; ///< MIT速度量程，rad/s；须与电机设置一致。
    p.TAU_MAX = 28.0f; ///< MIT扭矩量程，N·m；须与电机设置一致。
    return p;
}();
inline constexpr auto gripperMotor_R_motorType = CDevMtr::EMotorType::MTR_DM4340P; ///< 电机型号，仅用于设备类型标识。

/** @brief 按本文件参数注册九台电机；不启动控制或使能电机，失败返回APP_ERROR。 */
EAppStatus InitAllDevice();

} // namespace my_engineer

#endif // CONF_DEVICE_HPP