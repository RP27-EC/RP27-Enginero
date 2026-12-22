/******************************************************************************
 * @brief        板间通信系统类
 *
 * @file         sys_board_link.hpp
 * @author       sllllr (2997708711@qq.com)
 * @version      V2.0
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
 * @note  数据填充（update）暂留空，由后续补充。包结构体见设备层 CDevBoardLink。
 *
 */
class CSystemBoardLink final: public CSystemBase{
public:

	// 定义板间通信系统初始化参数结构体
	struct SSystemInitParam_BoardLink: public SSystemInitParam_Base{
		EDeviceID boardLinkDevID = EDeviceID::DEV_NULL; ///< 板间通信设备ID
	};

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
