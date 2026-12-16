/** @file conf_communication.cpp
 * @brief USART10传输绑定及板间通信业务参数表；任务由InitProcess统一创建。
 */
#include "Communication/conf_communication.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
CCommunication boardCommunication;
const CSystemBoardLink::SSettings boardLinkSettings = [] {
    CSystemBoardLink::SSettings p{};
    p.controlTimeout = pdMS_TO_TICKS(50); ///< 发射/云台控制有效期，ms转tick；到期撤销相应使能。
    p.refereeTimeout = pdMS_TO_TICKS(200); ///< 裁判信息有效期，ms转tick；过期清除可发数量等旧值。
    p.linkTimeout = pdMS_TO_TICKS(100); ///< 全链路离线阈值，ms转tick；无有效输入达到此时长即离线。
    p.gripperTimeout = pdMS_TO_TICKS(gripperConfig.commandTimeoutMs); ///< 钩爪有效期，读取唯一钩爪配置。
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
EAppStatus InitCommunication() {
    const auto found = InterfaceIDMap.find(EInterfaceID::INF_UART10);
    if (found == InterfaceIDMap.end() || found->second->interfaceType != CInfBase::EInfType::INF_UART)
        return APP_ERROR;
    // 保持CubeMX的115200/8N1；这里只绑定传输模块，不启动DMA、不创建任务。
    return boardCommunication.Init(*static_cast<CInfUART *>(found->second));
}
} // namespace my_engineer
