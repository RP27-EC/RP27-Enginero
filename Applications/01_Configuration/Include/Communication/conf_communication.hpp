/** @file conf_communication.hpp
 * @brief 通信对象与业务参数声明；实际数值集中在conf_communication.cpp。
 */
#ifndef CONF_COMMUNICATION_HPP
#define CONF_COMMUNICATION_HPP
#include "Communication/mod_communication.hpp"
#include "Board_Link/sys_board_link.hpp"
namespace my_engineer {
extern CCommunication boardCommunication;
extern const CSystemBoardLink::SSettings boardLinkSettings;
EAppStatus InitCommunication();
} // namespace my_engineer
#endif
