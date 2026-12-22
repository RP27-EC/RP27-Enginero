/******************************************************************************
 * @brief        板间通信系统
 *
 * @file         sys_board_link.cpp
 * @author       sllllr (2997708711@qq.com)
 * @version      V2.0
 * @date         2025-12-07
 *
 * @copyright    Copyright (c) 2025
 *
 ******************************************************************************/

#include "sys_board_link.hpp"

namespace my_engineer {

// 实例化一个板间通信系统
CSystemBoardLink SysBoardLink;

/**
 * @brief 初始化板间通信系统
 *
 * @param pStruct
 * @return EAppStatus
 */
EAppStatus CSystemBoardLink::InitSystem(SSystemInitParam_Base *pStruct) {

	// 检查参数及ID是否为空
	if (pStruct == nullptr) return APP_ERROR;
	if (pStruct->systemID == ESystemID::SYS_NULL) return APP_ERROR;

	// 类型转换
	auto &param = *reinterpret_cast<SSystemInitParam_BoardLink *>(pStruct);

	// 初始化板间通信设备
	systemID = param.systemID;
	auto it = DeviceIDMap.find(param.boardLinkDevID);
	if (it != DeviceIDMap.end() && it->second != nullptr) {
		pboardLink_ = static_cast<CDevBoardLink *>(it->second);
	}

	// 注册系统
	RegisterSystem_();

	systemStatus = APP_ERROR; ///< 初始化为error
	return APP_OK;
}

/**
 * @brief 更新处理
 *
 * @note  数据填充留空，由后续补充。注意：当前 sys_task.cpp 系统更新循环会跳过
 *        SYS_BOARD_LINK，发送调度生效前需要先恢复该调用。
 */
void CSystemBoardLink::UpdateHandler_() {
	// 检查系统状态
	if (systemStatus != APP_OK) return;
	if (!pboardLink_) return;

	// 更新副板信息
	UpdateBoardRxData_();
	// 更新发送数据包
	UpdateBoardTxPkg_();

	// TODO: 发送调度（新协议 4 个控制包），由后续补充
	// for (uint8_t i = 0; i < CDevBoardLink::PKT_COUNT; ++i) {
	//     pboardLink_->SendPackage(static_cast<CDevBoardLink::EPacketID>(i));
	// }
}

/**
 * @brief 更新副板信息
 *
 * @note  副板反馈 -> 系统层，留空由后续补充。
 */
void CSystemBoardLink::UpdateBoardRxData_() {
	if (systemStatus != APP_OK) return;
	if (!pboardLink_) return;

	// TODO: 从 pboardLink_ 的反馈包（gripperFdb_pkt/gimbalDualFdb_pkt/
	//       launcherFdb_pkt/fdbInfo_pkt）解析到系统层，由后续补充。
}

/**
 * @brief 更新发送数据包
 *
 * @note  系统层 -> 设备层，留空由后续补充。
 */
void CSystemBoardLink::UpdateBoardTxPkg_() {
	if (systemStatus != APP_OK) return;
	if (!pboardLink_) return;

	// TODO: 将系统层数据填充到 pboardLink_ 的控制包
	//       （launcherCtrl_pkt/gimbalDualCtrl_pkt/refereeInfo_pkt/gripperCtrl_pkt），
	//       由后续补充。
}

/**
 * @brief 心跳处理
 *
 */
void CSystemBoardLink::HeartbeatHandler_() {
	systemStatus = APP_OK;
}

} // namespace my_engineer
