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

	// 初始化控制器通信设备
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
 */
void CSystemBoardLink::UpdateHandler_() {
	// 检查系统状态
	if (systemStatus != APP_OK) return;

	// static uint8_t delay = 40;
	// delay -= 4;
	// if (delay > 0) return;
	// delay = 40; // 分频

    //此处先不分频，如果后面can负载爆了再说

	if (!pboardLink_) return;

	// 更新副板信息
	UpdateBoardRxData_();
	// 更新发送数据包
	UpdateBoardTxPkg_();

	// 获取当前系统时间
    uint32_t now = HAL_GetTick(); 
	static uint32_t last_control_send_time = 0;
	static uint32_t last_backarm_send_time = 0;
	static uint32_t last_forwardarm_send_time = 0;

    // 发送高频数据包 (1000Hz)
    if (now - last_control_send_time >= 1)
    {
        last_control_send_time = now;
		for (int i = CDevBoardLink::EPacketID::PKT_CTRL_LAUNCHER; i < CDevBoardLink::EPacketID::PKT_COUNT; ++i)
		{
			pboardLink_->SendPackage(static_cast<CDevBoardLink::EPacketID>(i));
		}
	}
}

/**
 * @brief 更新副板信息
 * 
 */
void CSystemBoardLink::UpdateBoardRxData_() {
	if (systemStatus != APP_OK) return;
	if (!pboardLink_) return;

	// 从设备层更新副板信息
    fdbInfo.pack_id = pboardLink_->fdbInfo_pkt.pack_id;
    fdbInfo.pack0_status = pboardLink_->fdbInfo_pkt.pack0_status;
    fdbInfo.pack1_status = pboardLink_->fdbInfo_pkt.pack1_status;
    fdbInfo.pack2_status = pboardLink_->fdbInfo_pkt.pack2_status;
    fdbInfo.pack3_status = pboardLink_->fdbInfo_pkt.pack3_status; ///< 这个说不存在成员不用管 vscode乱报错 ninja编译是可以过的
	
}

/**
 * @brief 更新发送数据包
 */
void CSystemBoardLink::UpdateBoardTxPkg_() {
    if (systemStatus != APP_OK) return;
    if (!pboardLink_) return;

    // 更新发送包的信息 将系统层的数据传递给设备层

	// ==================== 发射机构控制包 ====================
	pboardLink_->launcherCtrl_pkt.pack_id = launcherCtrl.pack_id;
	pboardLink_->launcherCtrl_pkt.launcher_enable = launcherCtrl.launcher_enable;
	pboardLink_->launcherCtrl_pkt.trigger_cmd = launcherCtrl.trigger_cmd;
	pboardLink_->launcherCtrl_pkt.feed_mode = launcherCtrl.feed_mode;
	pboardLink_->launcherCtrl_pkt.reserved_ctrl = launcherCtrl.reserved_ctrl;
	pboardLink_->launcherCtrl_pkt.reserved_state = launcherCtrl.reserved_state;

	// ==================== 云台双轴控制包 ====================
	pboardLink_->gimbalDualCtrl_pkt.pack_id = gimbalDualCtrl.pack_id;
	pboardLink_->gimbalDualCtrl_pkt.gimbal_enable = gimbalDualCtrl.gimbal_enable;
	pboardLink_->gimbalDualCtrl_pkt.ctrl_mode = gimbalDualCtrl.ctrl_mode;
	pboardLink_->gimbalDualCtrl_pkt.reserved_flg = gimbalDualCtrl.reserved_flg;
	pboardLink_->gimbalDualCtrl_pkt.yaw_rad = gimbalDualCtrl.yaw_rad;
	pboardLink_->gimbalDualCtrl_pkt.pitch_rad = gimbalDualCtrl.pitch_rad;

	// ==================== 勾爪控制包 ====================
	pboardLink_->gripperCtrl_pkt.pack_id = gripperCtrl.pack_id;
	pboardLink_->gripperCtrl_pkt.gripper_enable = gripperCtrl.gripper_enable;
	pboardLink_->gripperCtrl_pkt.grapple_ctrl_mode = gripperCtrl.grapple_ctrl_mode;
	pboardLink_->gripperCtrl_pkt.reserved_ctrl = gripperCtrl.reserved_ctrl;

	// ==================== 裁判系统信息包 ====================
	pboardLink_->refereeInfo_pkt.pack_id = refereeInfo.pack_id;
	pboardLink_->refereeInfo_pkt.remaining_heat = refereeInfo.remaining_heat;
	pboardLink_->refereeInfo_pkt.cooling_rate = refereeInfo.cooling_rate;
	pboardLink_->refereeInfo_pkt.allowed_shoot_count = refereeInfo.allowed_shoot_count;
	pboardLink_->refereeInfo_pkt.bullet_speed = refereeInfo.bullet_speed;
}

/**
 * @brief 心跳处理
 * 
 */
void CSystemBoardLink::HeartbeatHandler_() {
	systemStatus = APP_OK;
}

} // namespace my_engineer

