/** @file conf_system.hpp
 * @brief 系统对象声明与初始化入口；System负责连接通信与机构模块。
 */
#ifndef CONF_SYSTEM_HPP
#define CONF_SYSTEM_HPP
#include "Board_Link/sys_board_link.hpp"
#include "Core/sys_gripper.hpp"
#include "Core/sys_shoot.hpp"
#include "Core/sys_gimbal.hpp"
namespace my_engineer {
extern CSystemBoardLink systemBoardLink;
extern CSystemGripper systemGripper;
extern CSystemShoot systemShoot;
extern CSystemGimbal systemGimbal;
/**
 * @brief 连接已初始化的通信、钩爪、发射和双云台对象。
 * @details 在创建任务前依次建立板间链路、钩爪、发射及双云台系统的依赖；时间阈值从对应唯一配置读取。
 * @return 全部连接成功返回APP_OK；任一初始化失败返回APP_ERROR。
 */
EAppStatus InitAllSystem(); ///< 模块配置完成后、创建任务前调用。
} // namespace my_engineer
#endif
