/** @file conf_system.hpp
 * @brief 系统对象声明与初始化入口；System负责连接通信与机构模块。
 */
#ifndef CONF_SYSTEM_HPP
#define CONF_SYSTEM_HPP
#include "Board_Link/sys_board_link.hpp"
#include "Core/sys_gripper.hpp"
namespace my_engineer {
extern CSystemBoardLink systemBoardLink;
extern CSystemGripper systemGripper;
EAppStatus InitAllSystem(); ///< 模块配置完成后、创建任务前调用。
} // namespace my_engineer
#endif
