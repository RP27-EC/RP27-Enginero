#include "conf_device.hpp"

namespace my_engineer {

CDevMtrM3508 fricMotor_L;
CDevMtrM3508 fricMotor_R;
CDevMtrM3508 dialMotor;
CDevMtrDM_MIT gimbalMotor_Visualyaw;
CDevMtrM2006 gimbalMotor_Visualpitch;
CDevMtrDM_MIT gimbalMotor_Shootlyaw;
CDevMtrDM_MIT gimbalMotor_Shootlpitch;
CDevMtrDM_MIT gripperMotor_L;
CDevMtrDM_MIT gripperMotor_R;

EAppStatus InitAllDevice() {
    // CAN 与 ID 是模板占位值，接线后逐个修改。
    // MIT 映射单位：Q_MAX(编码器量程) 为 rad，DQ_MAX(速度量程) 为 rad/s，TAU_MAX(转矩量程) 为 N·m。
    // 本驱动 MasterID 用作反馈接收 ID，SlaveID 用作控制发送 ID。

    // 左摩擦轮：RM M3508，CAN1，DJI ID 1。
    {
        CDevMtrM3508::SMtrInitParam_M3508 fricMotor_L_initparam{};
        fricMotor_L_initparam.deviceID = EDeviceID::DEV_FRIC_MTR_L;
        fricMotor_L_initparam.interfaceID = EInterfaceID::INF_CAN1;
        fricMotor_L_initparam.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_1;
        if (fricMotor_L.InitDevice(&fricMotor_L_initparam) != APP_OK) return APP_ERROR;
    }

    // 右摩擦轮：RM M3508，CAN1，DJI ID 2。
    {
        CDevMtrM3508::SMtrInitParam_M3508 fricMotor_R_initparam{};
        fricMotor_R_initparam.deviceID = EDeviceID::DEV_FRIC_MTR_R;
        fricMotor_R_initparam.interfaceID = EInterfaceID::INF_CAN1;
        fricMotor_R_initparam.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_2;
        if (fricMotor_R.InitDevice(&fricMotor_R_initparam) != APP_OK) return APP_ERROR;
    }

    // 拨盘：RM M3508，CAN1，DJI ID 4。
    {
        CDevMtrM3508::SMtrInitParam_M3508 dialMotor_initparam{};
        dialMotor_initparam.deviceID = EDeviceID::DEV_DIAL_MTR;
        dialMotor_initparam.interfaceID = EInterfaceID::INF_CAN1;
        dialMotor_initparam.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_4;
        if (dialMotor.InitDevice(&dialMotor_initparam) != APP_OK) return APP_ERROR;
    }

    // 图传 Yaw：DM3510，MIT 模式。
    {
        CDevMtrDM_MIT::SMtrInitParam_DM_MIT gimbalMotor_Visualyaw_initparam{};
        gimbalMotor_Visualyaw_initparam.deviceID = EDeviceID::DEV_GIMBAL_MTR_VISUAL_YAW;
        gimbalMotor_Visualyaw_initparam.interfaceID = EInterfaceID::INF_CAN2;
        gimbalMotor_Visualyaw_initparam.MasterID = 0x11; // 反馈 ID
        gimbalMotor_Visualyaw_initparam.SlaveID = 0x01;  // 控制 ID
        gimbalMotor_Visualyaw_initparam.Q_MAX = 12.5f;
        gimbalMotor_Visualyaw_initparam.DQ_MAX = 280.0f;
        gimbalMotor_Visualyaw_initparam.TAU_MAX = 1.0f;
        gimbalMotor_Visualyaw.motorType = CDevMtr::EMotorType::MTR_DM3510;
        if (gimbalMotor_Visualyaw.InitDevice(&gimbalMotor_Visualyaw_initparam) != APP_OK) return APP_ERROR;
    }

    // 图传 Pitch：RM M2006，CAN2，DJI ID 3。
    {
        CDevMtrM2006::SMtrInitParam_M2006 gimbalMotor_Visualpitch_initparam{};
        gimbalMotor_Visualpitch_initparam.deviceID = EDeviceID::DEV_GIMBAL_MTR_VISUAL_PITCH;
        gimbalMotor_Visualpitch_initparam.interfaceID = EInterfaceID::INF_CAN2;
        gimbalMotor_Visualpitch_initparam.djiMtrID = CDevMtrDJI::EDjiMtrID::ID_3;
        if (gimbalMotor_Visualpitch.InitDevice(&gimbalMotor_Visualpitch_initparam) != APP_OK) return APP_ERROR;
    }

    // 发射 Yaw：DM4310，MIT 模式。
    {
        CDevMtrDM_MIT::SMtrInitParam_DM_MIT gimbalMotor_Shootlyaw_initparam{};
        gimbalMotor_Shootlyaw_initparam.deviceID = EDeviceID::DEV_GIMBAL_MTR_SHOOTL_YAW;
        gimbalMotor_Shootlyaw_initparam.interfaceID = EInterfaceID::INF_CAN2;
        gimbalMotor_Shootlyaw_initparam.MasterID = 0x12; // 反馈 ID
        gimbalMotor_Shootlyaw_initparam.SlaveID = 0x02;  // 控制 ID
        gimbalMotor_Shootlyaw_initparam.Q_MAX = 12.5f;
        gimbalMotor_Shootlyaw_initparam.DQ_MAX = 30.0f;
        gimbalMotor_Shootlyaw_initparam.TAU_MAX = 10.0f;
        gimbalMotor_Shootlyaw.motorType = CDevMtr::EMotorType::MTR_DM4310;
        if (gimbalMotor_Shootlyaw.InitDevice(&gimbalMotor_Shootlyaw_initparam) != APP_OK) return APP_ERROR;
    }

    // 发射 Pitch：DM4340P，MIT 模式。
    {
        CDevMtrDM_MIT::SMtrInitParam_DM_MIT gimbalMotor_Shootlpitch_initparam{};
        gimbalMotor_Shootlpitch_initparam.deviceID = EDeviceID::DEV_GIMBAL_MTR_SHOOTL_PITCH;
        gimbalMotor_Shootlpitch_initparam.interfaceID = EInterfaceID::INF_CAN2;
        gimbalMotor_Shootlpitch_initparam.MasterID = 0x13; // 反馈 ID
        gimbalMotor_Shootlpitch_initparam.SlaveID = 0x03;  // 控制 ID
        gimbalMotor_Shootlpitch_initparam.Q_MAX = 12.5f;
        gimbalMotor_Shootlpitch_initparam.DQ_MAX = 8.0f;
        gimbalMotor_Shootlpitch_initparam.TAU_MAX = 28.0f;
        gimbalMotor_Shootlpitch.motorType = CDevMtr::EMotorType::MTR_DM4340P;
        if (gimbalMotor_Shootlpitch.InitDevice(&gimbalMotor_Shootlpitch_initparam) != APP_OK) return APP_ERROR;
    }

    // 左勾爪：DM4340P，MIT 模式。
    {
        CDevMtrDM_MIT::SMtrInitParam_DM_MIT gripperMotor_L_initparam{};
        gripperMotor_L_initparam.deviceID = EDeviceID::DEV_GRIPPER_MTR_L;
        gripperMotor_L_initparam.interfaceID = EInterfaceID::INF_CAN3;
        gripperMotor_L_initparam.MasterID = 0x14; // 反馈 ID
        gripperMotor_L_initparam.SlaveID = 0x04;  // 控制 ID
        gripperMotor_L_initparam.Q_MAX = 12.5f;
        gripperMotor_L_initparam.DQ_MAX = 8.0f;
        gripperMotor_L_initparam.TAU_MAX = 28.0f;
        gripperMotor_L.motorType = CDevMtr::EMotorType::MTR_DM4340P;
        if (gripperMotor_L.InitDevice(&gripperMotor_L_initparam) != APP_OK) return APP_ERROR;
    }

    // 右勾爪：DM4340P，MIT 模式。
    {
        CDevMtrDM_MIT::SMtrInitParam_DM_MIT gripperMotor_R_initparam{};
        gripperMotor_R_initparam.deviceID = EDeviceID::DEV_GRIPPER_MTR_R;
        gripperMotor_R_initparam.interfaceID = EInterfaceID::INF_CAN3;
        gripperMotor_R_initparam.MasterID = 0x15; // 反馈 ID
        gripperMotor_R_initparam.SlaveID = 0x05;  // 控制 ID
        gripperMotor_R_initparam.Q_MAX = 12.5f;
        gripperMotor_R_initparam.DQ_MAX = 8.0f;
        gripperMotor_R_initparam.TAU_MAX = 28.0f;
        gripperMotor_R.motorType = CDevMtr::EMotorType::MTR_DM4340P;
        if (gripperMotor_R.InitDevice(&gripperMotor_R_initparam) != APP_OK) return APP_ERROR;
    }

    return APP_OK;
}

} // namespace my_engineer