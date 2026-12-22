/******************************************************************************
 * @brief        板间通信设备类
 *
 * @file         dev_board_link.hpp
 * @author       sllllr (2997708711@qq.com)
 * @version      V2.0
 * @date         2025-12-06
 *
 * @copyright    Copyright (c) 2025
 *
 ******************************************************************************/

#ifndef DEV_BOARD_LINK_HPP
#define DEV_BOARD_LINK_HPP

#include "dev_common.hpp"
#include "inf_uart.hpp"

namespace my_engineer{

/**
 * @brief 板间通信设备类
 *
 * @note  物理层：UART7；主板侧。包结构与副板约定见各结构体注释。
 *
 */
class CDevBoardLink final: public CDevBase{
public:

	// 定义板间通信设备初始化参数结构体
	struct SDevInitParam_BoardLink: public SDevInitParam_Base{
		EInterfaceID interfaceID = EInterfaceID::INF_NULL; ///< 串口ID
	};

	/**
     * @brief 数据包ID枚举
     * @note  pack_id位于每个数据包的第一个字节
     */
    enum EPacketID : uint8_t {
        PKT_CTRL_LAUNCHER   = 0,    ///< 发射机构控制（主板→副板）
        PKT_GIMBAL_CTRL     = 1,    ///< 云台双轴控制（主板→副板）
        PKT_REFEREE_INFO    = 2,    ///< 裁判系统信息（主板→副板）
        PKT_GRIPPER_CTRL    = 3,    ///< 勾爪设备控制（主板→副板）
        PKT_COUNT,                  ///< 控制包数量

        PKT_FEEDBACK_GRIPPER  = 0xFB, ///< 勾爪反馈（副板→主板）
        PKT_FEEDBACK_GIMBAL   = 0xFC, ///< 云台双轴反馈（副板→主板）
        PKT_FEEDBACK_LAUNCHER = 0xFD, ///< 发射机构反馈（副板→主板）
        PKT_FEEDBACK          = 0xFE, ///< 通用链路反馈（副板→主板）
    };

    /**
     * @brief 发射机构控制包（8字节）
     */
    struct SLauncherCtrlPack {
        uint8_t pack_id;                    ///< PKT_CTRL_LAUNCHER

        uint8_t launcher_enable : 1;        ///< 发射机构总使能：0锁定 1开启
        uint8_t trigger_cmd     : 1;        ///< 发射请求
        uint8_t feed_mode       : 1;        ///< 0停止 1单发
        uint8_t reserved_ctrl   : 5;        ///< 预留

        uint8_t reserved_state;             ///< 预留
        uint8_t reserved[5];                ///< 预留，补足8字节
    } __packed launcherCtrl_pkt = {};
    static_assert(sizeof(SLauncherCtrlPack) == 8, "SLauncherCtrlPack must be 8 bytes");

    /**
     * @brief 发射机构反馈包（8字节）
     */
    struct SLauncherFeedbackPack {
        uint8_t pack_id;                    ///< PKT_FEEDBACK_LAUNCHER

        uint8_t launcher_state : 2;         ///< 00锁定 01开启 10异常 11保留
        uint8_t ready_to_fire  : 1;         ///< 准备好发射
        uint8_t reserved_st    : 5;         ///< 预留

        uint8_t fric1_heartbeat : 2;        ///< 摩擦轮1：00离线 01在线
        uint8_t fric2_heartbeat : 2;        ///< 摩擦轮2：00离线 01在线
        uint8_t feed_heartbeat  : 2;        ///< 拨盘电机：00离线 01在线
        uint8_t reserved_hb     : 2;        ///< 预留

        uint8_t fault_code;                 ///< 0正常 1堵转 2离线
        uint8_t reserved[4];                ///< 预留，补足8字节
    } __packed launcherFdb_pkt = {};
    static_assert(sizeof(SLauncherFeedbackPack) == 8, "SLauncherFeedbackPack must be 8 bytes");

    /**
     * @brief 云台双轴控制包（12字节）
     */
    struct SGimbalDualCtrlPack {
        uint8_t pack_id;                    ///< PKT_GIMBAL_CTRL

        uint8_t gimbal_enable : 1;          ///< 图传/云台总使能
        uint8_t ctrl_mode     : 1;          ///< 0机械 1陀螺仪
        uint8_t reserved_flg  : 6;          ///< 预留

        float yaw_rad;                      ///< yaw 控制
        float pitch_rad;                    ///< pitch 控制
        uint8_t reserved[2];                ///< 预留，对齐12字节
    } __packed gimbalDualCtrl_pkt = {};
    static_assert(sizeof(SGimbalDualCtrlPack) == 12, "SGimbalDualCtrlPack must be 12 bytes");

    /**
     * @brief 云台双轴反馈包（12字节）
     */
    struct SGimbalDualFeedbackPack {
        uint8_t pack_id;                    ///< PKT_FEEDBACK_GIMBAL

        uint8_t yaw_online          : 2;    ///< yaw 在线
        uint8_t pitch_online        : 2;    ///< pitch 在线
        uint8_t gimbal_motor_online : 2;    ///< 图传电机在线
        uint8_t reserved_flg        : 2;    ///< 预留

        uint8_t gimbal_enable_status : 1;   ///< 当前使能状态
        uint8_t ctrl_mode_status     : 1;   ///< 当前模式：0机械 1陀螺仪
        uint8_t reserved_flg2        : 6;   ///< 预留

        float yaw_rad;                      ///< 当前 yaw 位置
        float pitch_rad;                    ///< 当前 pitch 位置
        uint8_t reserved[1];                ///< 预留，对齐12字节
    } __packed gimbalDualFdb_pkt = {};
    static_assert(sizeof(SGimbalDualFeedbackPack) == 12, "SGimbalDualFeedbackPack must be 12 bytes");

    /**
     * @brief 裁判系统信息包
     * @note  spec 标题标注 8 字节，但按字段累加为 10 字节（float bullet_speed 占 4 字节）。
     *        已按字段实现为 10 字节，请核对副板侧实际长度。
     */
    struct SRefereeInfoPack {
        uint8_t pack_id;                    ///< PKT_REFEREE_INFO

        uint16_t remaining_heat;            ///< 当前剩余热量
        uint16_t cooling_rate;              ///< 冷却速度，单位与裁判系统一致
        uint8_t  allowed_shoot_count;       ///< 当前允许发射子弹数
        float bullet_speed;                 ///< 弹速
    } __packed refereeInfo_pkt = {};
    static_assert(sizeof(SRefereeInfoPack) == 10, "SRefereeInfoPack must be 10 bytes");

    /**
     * @brief 勾爪控制包（8字节）
     */
    struct SGripperCtrlPack {
        uint8_t pack_id;                    ///< PKT_GRIPPER_CTRL

        uint8_t gripper_enable : 1;         ///< 勾爪总使能：0关闭 1使能
        uint8_t grapple_ctrl_mode : 2;      ///< 勾爪模式控制
        uint8_t reserved_ctrl  : 5;         ///< 预留

        uint8_t reserved[6];                ///< 预留，补足8字节
    } __packed gripperCtrl_pkt = {};
    static_assert(sizeof(SGripperCtrlPack) == 8, "SGripperCtrlPack must be 8 bytes");

    /**
     * @brief 勾爪反馈包（8字节）
     */
    struct SGripperFeedbackPack {
        uint8_t pack_id;                    ///< PKT_FEEDBACK_GRIPPER

        uint8_t gripper_online : 2;         ///< 00离线 01在线
        uint8_t gripper_state  : 2;         ///< 0 wait 1 find_step 2 climbing 3保留/非法
        uint8_t reserved_flg   : 4;         ///< 预留

        uint8_t gripper_state_feedback : 2; ///< 反馈当前状态位
        uint8_t reserved_flg2          : 6; ///< 预留

        uint8_t reserved[5];                ///< 预留，补足8字节
    } __packed gripperFdb_pkt = {};
    static_assert(sizeof(SGripperFeedbackPack) == 8, "SGripperFeedbackPack must be 8 bytes");

    /**
     * @brief 通用链路反馈包（8字节）
     */
    struct SFeedbackPack {
        uint8_t pack_id;                    ///< PKT_FEEDBACK

        uint8_t pack0_status : 1;
        uint8_t pack1_status : 1;
        uint8_t pack2_status : 1;
        uint8_t pack3_status : 1;
        uint8_t pack_status  : 4;

        uint8_t link_status;                ///< 0=RESET 1=OFFLINE 2=ONLINE
        uint8_t reserved[5];                ///< 预留
    } __packed fdbInfo_pkt = {};
    static_assert(sizeof(SFeedbackPack) == 8, "SFeedbackPack must be 8 bytes");

	enum class EBoardLinkStatus {
		RESET,
		OFFLINE,
		ONLINE,
	} boardLinkStatus = EBoardLinkStatus::RESET; ///< 板间通信状态

	CDevBoardLink() {deviceType = EDevType::DEV_BOARD_LINK; }

	EAppStatus InitDevice(const SDevInitParam_Base *pStructInitParam) override;

	EAppStatus SendPackage(EPacketID pack_id);

private:

	CInfUART *uartInterface_ = nullptr; ///< 串口接口指针

	/**
	 * @brief 双缓冲区：消除 UART ISR 与主循环之间的数据竞态
	 * rxBuffers_[rxWriteIdx_] —— ISR 写入端；rxBuffers_[1-rxWriteIdx_] —— 主循环读取端
	 */
	std::array<uint8_t, 64> rxBuffers_[2] = {};
	volatile uint8_t rxWriteIdx_ = 0;   ///< ISR 当前写入的缓冲区索引
	volatile bool rxNewData_ = false;   ///< ISR 置位，主循环清除

	uint32_t rxTimestamp_ = 0; ///< 接收时间戳

	void UpdateHandler_() override;

	void HeartbeatHandler_() override;

	EAppStatus ResolveRxPackage_(std::array<uint8_t, 64> &buffer);

	/// 根据 pack_id 返回该包长度；非法返回 0
	static size_t GetPacketLen(uint8_t pack_id);
};

} // namespace my_engineer

#endif // DEV_BOARD_LINK_HPP
