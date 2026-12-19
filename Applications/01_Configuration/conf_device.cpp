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

/** @brief 按头文件配置注册九台电机；任一设备初始化失败即返回APP_ERROR。 */
EAppStatus InitAllDevice() {
    // 左摩擦轮：RM M3508，CAN1，DJI ID 1。
    if (fricMotor_L.InitDevice(&fricMotor_L_initparam) != APP_OK) return APP_ERROR;
    // 右摩擦轮：RM M3508，CAN1，DJI ID 2。
    if (fricMotor_R.InitDevice(&fricMotor_R_initparam) != APP_OK) return APP_ERROR;
    // 拨盘：RM M3508，CAN1，DJI ID 4。
    if (dialMotor.InitDevice(&dialMotor_initparam) != APP_OK) return APP_ERROR;
    // 图传 Yaw：DM3510，MIT 模式。
    gimbalMotor_Visualyaw.motorType = gimbalMotor_Visualyaw_motorType;
    if (gimbalMotor_Visualyaw.InitDevice(&gimbalMotor_Visualyaw_initparam) != APP_OK) return APP_ERROR;
    // 图传 Pitch：RM M2006，CAN2，DJI ID 3。
    if (gimbalMotor_Visualpitch.InitDevice(&gimbalMotor_Visualpitch_initparam) != APP_OK) return APP_ERROR;
    // 发射 Yaw：DM4310，MIT 模式。
    gimbalMotor_Shootlyaw.motorType = gimbalMotor_Shootlyaw_motorType;
    if (gimbalMotor_Shootlyaw.InitDevice(&gimbalMotor_Shootlyaw_initparam) != APP_OK) return APP_ERROR;
    // 发射 Pitch：DM4340P，MIT 模式。
    gimbalMotor_Shootlpitch.motorType = gimbalMotor_Shootlpitch_motorType;
    if (gimbalMotor_Shootlpitch.InitDevice(&gimbalMotor_Shootlpitch_initparam) != APP_OK) return APP_ERROR;
    // 左勾爪：DM4340P，MIT 模式。
    gripperMotor_L.motorType = gripperMotor_L_motorType;
    if (gripperMotor_L.InitDevice(&gripperMotor_L_initparam) != APP_OK) return APP_ERROR;
    // 右勾爪：DM4340P，MIT 模式。
    gripperMotor_R.motorType = gripperMotor_R_motorType;
    if (gripperMotor_R.InitDevice(&gripperMotor_R_initparam) != APP_OK) return APP_ERROR;
    return APP_OK;
}

} // namespace my_engineer
