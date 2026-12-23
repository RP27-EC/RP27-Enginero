/******************************************************************************
 * @brief        板间通信系统类
 * 
 * @file         sys_board_link.hpp
 * @author       sllllr (2997708711@qq.com)
 * @version      V1.0
 * @date         2025-12-07
 * 
 * @copyright    Copyright (c) 2025
 * 
 ******************************************************************************/

#ifndef SYS_BOARD_LINK_HPP
#define SYS_BOARD_LINK_HPP

#include "sys_common.hpp"
#include "Device.hpp"

namespace my_engineer {

/**
 * @brief 板间通信系统类
 * 
 */
class CSystemBoardLink final: public CSystemBase{
public:

	// 定义板间通信系统初始化参数结构体
	struct SSystemInitParam_BoardLink: public SSystemInitParam_Base{
		EDeviceID boardLinkDevID = EDeviceID::DEV_NULL; ///< 板间通信设备ID
	};

    //发送信息结构体

	/**
	 * @brief 发射机构控制包（8字节）
	 */
	struct SLauncherCtrlPack
	{
		uint8_t pack_id; ///< PKT_CTRL_LAUNCHER

		uint8_t launcher_enable : 1; ///< 发射机构总使能：0锁定 1开启
		uint8_t trigger_cmd : 1;	 ///< 发射请求
		uint8_t feed_mode : 1;		 ///< 0停止 1单发
		uint8_t reserved_ctrl : 5;	 ///< 预留

		uint8_t reserved_state; ///< 预留
		uint8_t reserved[5];	///< 预留，补足8字节
	} __packed launcherCtrl = {};

	/**
	 * @brief 云台双轴控制包（12字节）
	 */
	struct SGimbalDualCtrlPack
	{
		uint8_t pack_id; ///< PKT_GIMBAL_CTRL

		uint8_t gimbal_enable : 1; ///< 图传/云台总使能
		uint8_t ctrl_mode : 1;	   ///< 0机械 1陀螺仪
		uint8_t reserved_flg : 6;  ///< 预留

		float yaw_rad;		 ///< yaw 控制
		float pitch_rad;	 ///< pitch 控制
		uint8_t reserved[2]; ///< 预留，对齐12字节
	} __packed gimbalDualCtrl = {};

	/**
	 * @brief 裁判系统信息包
	 * @note  10字节
	 */
	struct SRefereeInfoPack
	{
		uint8_t pack_id; ///< PKT_REFEREE_INFO

		uint16_t remaining_heat;	 ///< 当前剩余热量
		uint16_t cooling_rate;		 ///< 冷却速度，单位与裁判系统一致
		uint8_t allowed_shoot_count; ///< 当前允许发射子弹数
		float bullet_speed;			 ///< 弹速
	} __packed refereeInfo = {};

	/**
	 * @brief 勾爪控制包（8字节）
	 */
	struct SGripperCtrlPack
	{
		uint8_t pack_id; ///< PKT_GRIPPER_CTRL

		uint8_t gripper_enable : 1;	   ///< 勾爪总使能：0关闭 1使能
		uint8_t grapple_ctrl_mode : 2; ///< 勾爪模式控制
		uint8_t reserved_ctrl : 5;	   ///< 预留

		uint8_t reserved[6]; ///< 预留，补足8字节
	} __packed gripperCtrl = {};

	

    // 接收信息结构体
	/**
	 * @brief 发射机构反馈包（8字节）
	 */
	struct SLauncherFeedbackPack
	{
		uint8_t pack_id; ///< PKT_FEEDBACK_LAUNCHER

		uint8_t launcher_state : 2; ///< 00锁定 01开启 10异常 11保留
		uint8_t ready_to_fire : 1;	///< 准备好发射
		uint8_t reserved_st : 5;	///< 预留

		uint8_t fric1_heartbeat : 2; ///< 摩擦轮1：00离线 01在线
		uint8_t fric2_heartbeat : 2; ///< 摩擦轮2：00离线 01在线
		uint8_t feed_heartbeat : 2;	 ///< 拨盘电机：00离线 01在线
		uint8_t reserved_hb : 2;	 ///< 预留

		uint8_t fault_code;	 ///< 0正常 1堵转 2离线
		uint8_t reserved[4]; ///< 预留，补足8字节
	} __packed launcherFdb = {};

	/**
	 * @brief 云台双轴反馈包（12字节）
	 */
	struct SGimbalDualFeedbackPack
	{
		uint8_t pack_id; ///< PKT_FEEDBACK_GIMBAL

		uint8_t yaw_online : 2;			 ///< yaw 在线
		uint8_t pitch_online : 2;		 ///< pitch 在线
		uint8_t gimbal_motor_online : 2; ///< 图传电机在线
		uint8_t reserved_flg : 2;		 ///< 预留

		uint8_t gimbal_enable_status : 1; ///< 当前使能状态
		uint8_t ctrl_mode_status : 1;	  ///< 当前模式：0机械 1陀螺仪
		uint8_t reserved_flg2 : 6;		  ///< 预留

		float yaw_rad;		 ///< 当前 yaw 位置
		float pitch_rad;	 ///< 当前 pitch 位置
		uint8_t reserved[1]; ///< 预留，对齐12字节
	} __packed gimbalDualFdb = {};

	/**
	 * @brief 勾爪反馈包（8字节）
	 */
	struct SGripperFeedbackPack
	{
		uint8_t pack_id; ///< PKT_FEEDBACK_GRIPPER

		uint8_t gripper_online : 2; ///< 00离线 01在线
		uint8_t gripper_state : 2;	///< 0 wait 1 find_step 2 climbing 3保留/非法
		uint8_t reserved_flg : 4;	///< 预留

		uint8_t gripper_state_feedback : 2; ///< 反馈当前状态位
		uint8_t reserved_flg2 : 6;			///< 预留

		uint8_t reserved[5]; ///< 预留，补足8字节
	} __packed gripperFdb = {};

	/**
	 * @brief 通用链路反馈包（8字节）
	 */
	struct SFeedbackPack
	{
		uint8_t pack_id; ///< PKT_FEEDBACK

		uint8_t pack0_status : 1;
		uint8_t pack1_status : 1;
		uint8_t pack2_status : 1;
		uint8_t pack3_status : 1;
		uint8_t pack_status : 4;

		uint8_t link_status; ///< 0=RESET 1=OFFLINE 2=ONLINE
		uint8_t reserved[5]; ///< 预留
	} __packed fdbInfo = {};

	// 初始化系统
	EAppStatus InitSystem(SSystemInitParam_Base *pStruct) final;

private:

	// 板间通信设备指针
	CDevBoardLink *pboardLink_ = nullptr;

	void UpdateHandler_() final;

	void HeartbeatHandler_() final;

	// 更新接收包信息
	void UpdateBoardRxData_();

	// 更新发送包信息
	void UpdateBoardTxPkg_();

};

extern CSystemBoardLink SysBoardLink;

}   // namespace my_engineer

#endif // SYS_BOARD_LINK_HPP
