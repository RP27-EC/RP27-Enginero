/**
 * @file conf_gripper.cpp
 * @brief 钩爪参数实例与设备绑定；任务统一由InitProcess创建。
 * @details 左右索引0/1；配置目标采用电机反馈坐标，角度deg、速度rad/s、扭矩N·m。
 *          CAN接口、控制/反馈ID、PMAX/VMAX/TMAX仍在Include/conf_device.hpp配置，不在此重复。
 *          机械阈值需按实际钩爪零位和负载调节；不执行永久置零。
 */
#include "Chassis/conf_gripper.hpp"
#include "conf_device.hpp"
#include "inf_can.hpp"

namespace my_engineer {

const SGripperConfig gripperConfig = GRIPPER_DEFAULT_CONFIG;

CModGripper gripperModule;

EAppStatus InitGripper() {
    // 直接绑定已有对象，不另行注册电机、不改两台电机的CAN/ID和MIT量程。
    if (gripperModule.Init(gripperMotor_L, gripperMotor_R, gripperConfig) != APP_OK)
        return APP_ERROR;
    const auto canID = gripperMotor_L.GetCanInterfaceID();
    if (canID != gripperMotor_R.GetCanInterfaceID()) return APP_ERROR;
    const auto found = InterfaceIDMap.find(canID);
    if (found == InterfaceIDMap.end() || found->second->interfaceType != CInfBase::EInfType::INF_CAN)
        return APP_ERROR;
    // 两台钩爪当前绑定CAN3，只启动该接口；其余已注册电机不会被使能。
    if (found->second->interfaceStatus != APP_BUSY && found->second->StartTransfer() != APP_OK)
        return APP_ERROR;
    return APP_OK;
}
} // namespace my_engineer
