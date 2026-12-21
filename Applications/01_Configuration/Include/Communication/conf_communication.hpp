/** @file conf_communication.hpp
 * @brief 通信配置入口；包有效期、发送分频和相位均在本文件填写。
 */
#ifndef CONF_COMMUNICATION_HPP
#define CONF_COMMUNICATION_HPP
#include "Communication/mod_communication.hpp"
#include "Board_Link/sys_board_link.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
extern CCommunication boardCommunication;
constexpr uint32_t MASTER_LINK_TIMEOUT_MS=50; ///< 主板全链路有效期ms；最终输出和RX数据年龄共用。
/** @brief 板间通信默认策略；毫秒转换为RTOS tick，钩爪有效期读取钩爪配置。 */
inline constexpr CSystemBoardLink::SSettings BOARD_LINK_DEFAULT_SETTINGS = [] {
    CSystemBoardLink::SSettings p{};
    p.controlTimeout = pdMS_TO_TICKS(50); ///< 发射/云台控制有效期，ms转tick；到期撤销相应使能。
    p.refereeTimeout = pdMS_TO_TICKS(200); ///< 裁判信息有效期，ms转tick；过期清除可发数量等旧值。
    p.linkTimeout = pdMS_TO_TICKS(MASTER_LINK_TIMEOUT_MS); ///< 全链路离线阈值，ms转tick；无有效输入达到此时长即离线。
    p.gripperTimeout = pdMS_TO_TICKS(GRIPPER_DEFAULT_CONFIG.commandTimeoutMs); ///< 钩爪有效期，读取唯一钩爪配置。
    p.txDivider[0] = 1; ///< 0xFC分频，1ms基准每次发送请求，逻辑1000Hz。
    p.txDivider[1] = 2; ///< 0xFD分频，每2次调度发送请求，逻辑500Hz。
    p.txDivider[2] = 2; ///< 0xFB分频，每2次调度发送请求，逻辑500Hz。
    p.txDivider[3] = 2; ///< 0xFE分频，每2次调度发送请求，逻辑500Hz。
    p.txPhase[0] = 0; ///< 0xFC相位，divider=1时固定0。
    p.txPhase[1] = 0; ///< 0xFD放在偶数相位，与0xFB同批。
    p.txPhase[2] = 0; ///< 0xFB放在偶数相位，与0xFD同批。
    p.txPhase[3] = 1; ///< 0xFE放在奇数相位，分散瞬时发送量；须小于对应divider。
    return p;
}();
extern const CSystemBoardLink::SSettings boardLinkSettings;
EAppStatus InitCommunication();
} // namespace my_engineer
#endif
