/** @file conf_system.cpp
 * @brief 配置系统对象之间的连接，不在模块内部引入跨模块业务依赖。
 */
#include "System/conf_system.hpp"
#include "Communication/conf_communication.hpp"
#include "Chassis/conf_gripper.hpp"
#include "Shoot/conf_shoot.hpp"
#include "conf_device.hpp"
namespace my_engineer {
CSystemBoardLink systemBoardLink;
CSystemGripper systemGripper;
CSystemShoot systemShoot;
CSystemGimbal systemGimbal;
/**
 * @brief 连接已初始化的通信、钩爪、发射和双云台对象。
 * @details 在创建任务前依次建立板间链路、钩爪、发射及双云台系统的依赖；时间阈值从对应唯一配置读取。
 * @return 全部连接成功返回APP_OK；任一初始化失败返回APP_ERROR。
 */
EAppStatus InitAllSystem() {
    if (systemBoardLink.Init(boardCommunication, boardLinkSettings) != APP_OK) return APP_ERROR;
    // 时间阈值从同一钩爪配置读取，不在System内另写一份数值。
    if (systemGripper.Init(gripperModule, systemBoardLink, gripperConfig.commandTimeoutMs) != APP_OK) return APP_ERROR;
    if(systemShoot.Init(shootFriction, shootDial, systemBoardLink, fricMotor_L, fricMotor_R, dialMotor)!=APP_OK)return APP_ERROR;
    return systemGimbal.Init(gimbalModule,atomImu,systemBoardLink,gimbalMotor_Shootlyaw,gimbalMotor_Shootlpitch,gimbalMotor_Visualyaw,gimbalMotor_Visualpitch);
}
} // namespace my_engineer
