/******************************************************************************
 * @brief        板间通信设备
 *
 * @file         dev_board_link.cpp
 * @author       sllllr (2997708711@qq.com)
 * @version      V2.0
 * @date         2025-12-06
 *
 * @copyright    Copyright (c) 2025
 *
 ******************************************************************************/

#include "dev_board_link.hpp"

namespace my_engineer{

/**
 * @brief 根据包ID获取包长度
 *
 * @param pack_id 包ID
 * @return size_t 包长度，非法返回0
 */
size_t CDevBoardLink::GetPacketLen(uint8_t pack_id){
	switch (pack_id) {
		case PKT_CTRL_LAUNCHER:      return sizeof(SLauncherCtrlPack);
		case PKT_GIMBAL_CTRL:        return sizeof(SGimbalDualCtrlPack);
		case PKT_REFEREE_INFO:       return sizeof(SRefereeInfoPack);
		case PKT_GRIPPER_CTRL:       return sizeof(SGripperCtrlPack);
		case PKT_FEEDBACK_GRIPPER:   return sizeof(SGripperFeedbackPack);
		case PKT_FEEDBACK_GIMBAL:    return sizeof(SGimbalDualFeedbackPack);
		case PKT_FEEDBACK_LAUNCHER:  return sizeof(SLauncherFeedbackPack);
		case PKT_FEEDBACK:           return sizeof(SFeedbackPack);
		default:                     return 0;
	}
}

/**
 * @brief 初始化板间通信设备
 *
 * @retval EAppStatus
 */
EAppStatus CDevBoardLink::InitDevice(const SDevInitParam_Base *pStructInitParam){

	// 检查param是否正确
	if (pStructInitParam == nullptr) return APP_ERROR;
	if (pStructInitParam->deviceID == EDeviceID::DEV_NULL) return APP_ERROR;

	// 类型转换
	auto &boardLinkParam = *static_cast<const SDevInitParam_BoardLink *>(pStructInitParam);
	deviceID = boardLinkParam.deviceID;
	uartInterface_ = reinterpret_cast<CInfUART *>(InterfaceIDMap.at(boardLinkParam.interfaceID));

	// 注册串口接收回调，ISR 中写入当前写缓冲区，主循环读另一个缓冲区
	auto callback = [this](auto &buffer, auto len) {
		if (len > rxBuffers_[0].size()) return;
		auto &writeBuf = rxBuffers_[rxWriteIdx_];
		std::copy(buffer.data(), buffer.data() + len, writeBuf.data());
		if (len < writeBuf.size()) {
			std::fill(writeBuf.begin() + len, writeBuf.end(), 0);
		}
		rxNewData_ = true;
		rxTimestamp_ = HAL_GetTick();
	};

	RegisterDevice_();
	uartInterface_->RegisterRxSaveDataCallback(callback);

	deviceStatus = APP_OK;
	boardLinkStatus = EBoardLinkStatus::OFFLINE;

	return APP_OK;
}

/**
 * @brief 发送数据包
 *
 * @param pack_id 包ID
 * @return EAppStatus
 */
EAppStatus CDevBoardLink::SendPackage(EPacketID pack_id){

	// 检查设备状态
	if (deviceStatus == APP_RESET) return APP_ERROR;

	switch (pack_id)
	{
		case PKT_CTRL_LAUNCHER:{
			launcherCtrl_pkt.pack_id = PKT_CTRL_LAUNCHER;
			return uartInterface_->Transmit(reinterpret_cast<uint8_t *>(&launcherCtrl_pkt), sizeof(launcherCtrl_pkt));
		}
		case PKT_GIMBAL_CTRL:{
			gimbalDualCtrl_pkt.pack_id = PKT_GIMBAL_CTRL;
			return uartInterface_->Transmit(reinterpret_cast<uint8_t *>(&gimbalDualCtrl_pkt), sizeof(gimbalDualCtrl_pkt));
		}
		case PKT_REFEREE_INFO:{
			refereeInfo_pkt.pack_id = PKT_REFEREE_INFO;
			return uartInterface_->Transmit(reinterpret_cast<uint8_t *>(&refereeInfo_pkt), sizeof(refereeInfo_pkt));
		}
		case PKT_GRIPPER_CTRL:{
			gripperCtrl_pkt.pack_id = PKT_GRIPPER_CTRL;
			return uartInterface_->Transmit(reinterpret_cast<uint8_t *>(&gripperCtrl_pkt), sizeof(gripperCtrl_pkt));
		}
		default:
			return APP_ERROR;
	}
}

/**
 * @brief 更新设备
 *
 * @retval EAppStatus
 */
void CDevBoardLink::UpdateHandler_(){

	if (deviceStatus == APP_RESET) return;

	if (rxNewData_ && rxTimestamp_ > lastHeartbeatTime_) {
		// 临界区：仅交换索引 + 清标志位，耗时极短
		__disable_irq();
		uint8_t readIdx = rxWriteIdx_;      // 拿到刚写完的缓冲区
		rxWriteIdx_ = 1 - rxWriteIdx_;      // ISR 下次写入另一个缓冲区
		rxNewData_ = false;
		__enable_irq();

		ResolveRxPackage_(rxBuffers_[readIdx]);
	}
}

/**
 * @brief 设备心跳
 *
 * @retval EAppStatus
 */
void CDevBoardLink::HeartbeatHandler_(){

	if (deviceStatus == APP_RESET) return;

	if (HAL_GetTick() - lastHeartbeatTime_ > 1000) {
		deviceStatus = APP_ERROR;
		boardLinkStatus = EBoardLinkStatus::OFFLINE;
	}
	else {
		deviceStatus = APP_OK;
		boardLinkStatus = EBoardLinkStatus::ONLINE;
	}
}

/**
 * @brief 解析接收数据包
 *
 * @param buffer 待解析的缓冲区（由 UpdateHandler_ 传入已交换的读缓冲区）
 * @retval EAppStatus
 */
EAppStatus CDevBoardLink::ResolveRxPackage_(std::array<uint8_t, 64> &buffer){

	// 检查设备状态
	if (deviceStatus == APP_RESET) return APP_ERROR;

	// TODO: spec 未定义 SOF/CRC，这里按“每段 DMA-idle 对应一个完整包”解析。
	//       若副板连续发包无间隔，需要补充帧头/校验分帧。
	uint8_t pack_id = buffer[0];
	size_t len = GetPacketLen(pack_id);
	if (len != 0 && len <= buffer.size()) {
		switch (pack_id) {
			case PKT_FEEDBACK_GRIPPER:{
				gripperFdb_pkt = *reinterpret_cast<SGripperFeedbackPack *>(buffer.data());
				break;
			}
			case PKT_FEEDBACK_GIMBAL:{
				gimbalDualFdb_pkt = *reinterpret_cast<SGimbalDualFeedbackPack *>(buffer.data());
				break;
			}
			case PKT_FEEDBACK_LAUNCHER:{
				launcherFdb_pkt = *reinterpret_cast<SLauncherFeedbackPack *>(buffer.data());
				break;
			}
			case PKT_FEEDBACK:{
				fdbInfo_pkt = *reinterpret_cast<SFeedbackPack *>(buffer.data());
				break;
			}
			default:
				break;
		}
	}

	buffer.fill(0);
	lastHeartbeatTime_ = HAL_GetTick();

	return APP_OK;
}

} // namespace my_engineer
