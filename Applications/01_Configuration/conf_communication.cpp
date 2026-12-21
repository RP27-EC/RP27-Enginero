/** @file conf_communication.cpp
 * @brief USART10传输绑定及板间通信业务参数表；任务由InitProcess统一创建。
 */
#include "Communication/conf_communication.hpp"
#include "Chassis/conf_gripper.hpp"
namespace my_engineer {
CCommunication boardCommunication;
const CSystemBoardLink::SSettings boardLinkSettings = BOARD_LINK_DEFAULT_SETTINGS;
EAppStatus InitCommunication() {
    const auto found = InterfaceIDMap.find(EInterfaceID::INF_UART10);
    if (found == InterfaceIDMap.end() || found->second->interfaceType != CInfBase::EInfType::INF_UART)
        return APP_ERROR;
    // 保持CubeMX的115200/8N1；这里只绑定传输模块，不启动DMA、不创建任务。
    return boardCommunication.Init(*static_cast<CInfUART *>(found->second),MASTER_LINK_TIMEOUT_MS);
}
} // namespace my_engineer
