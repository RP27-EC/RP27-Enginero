/** @file conf_system.cpp
 * @brief 配置系统对象之间的连接，不在模块内部引入跨模块业务依赖。
 */
#include "System/conf_system.hpp"
#include "Communication/conf_communication.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
CSystemBoardLink systemBoardLink;
CSystemGripper systemGripper;
EAppStatus InitAllSystem() {
    if (systemBoardLink.Init(boardCommunication, boardLinkSettings) != APP_OK) return APP_ERROR;
    // 时间阈值从同一钩爪配置读取，不在System内另写一份数值。
    return systemGripper.Init(gripperModule, systemBoardLink, gripperConfig.commandTimeoutMs);
}
} // namespace my_engineer
