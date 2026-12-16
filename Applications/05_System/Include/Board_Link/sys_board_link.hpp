/**
 * @file sys_board_link.hpp
 * @brief 板间通信系统：业务包有效期、命令交接、反馈汇总和发送策略。
 * @details 接收任务逐包更新命令，控制任务消费快照并发布反馈，发送任务按分频提交。
 *          本类不创建任务，所有可调时间/分频由conf_communication.cpp统一赋值。
 */
#ifndef SYS_BOARD_LINK_HPP
#define SYS_BOARD_LINK_HPP
#include "Communication/mod_communication.hpp"
namespace my_engineer {
class CSystemBoardLink {
public:
    struct SSettings {
        TickType_t controlTimeout; ///< 发射/云台控制包有效期，tick。
        TickType_t refereeTimeout; ///< 裁判包有效期，tick。
        TickType_t linkTimeout;    ///< 全链路无有效控制包时的离线阈值，tick。
        TickType_t gripperTimeout; ///< 钩爪包有效期，取自conf_gripper，tick。
        uint32_t txDivider[4];     ///< FC/FD/FB/FE发送分频，单位为1ms调度次数。
        uint32_t txPhase[4];       ///< 对应包的分频相位，必须小于其divider。
    };
    /** @brief 提供给系统协调层的命令快照，不传入机构模块。 */
    struct SCommands {
        communication::SLauncherCtrlPack launcher;
        communication::SGimbalDualCtrlPack gimbal;
        communication::SRefereeInfoPack referee;
        communication::SGripperCtrlPack gripper;
        bool valid[4]{};           ///< 包已收到且未超时，按0x00~0x03索引，不代表动作ACK。
        TickType_t timestamp[4]{}; ///< 包最近解析时刻，tick，可自然回绕。
        uint32_t revision[4]{};    ///< 每收到对应有效包递增，供消费侧识别更新。
        uint32_t triggerEdges = 0; ///< 有效发射上升沿累计数，保留同批数据中的中间沿。
        communication::ELinkStatus link = communication::ELinkStatus::RESET;
    };
    struct SStatistics {
        uint32_t rxFrames = 0, rxIgnored = 0; ///< 系统接受/拒绝的业务包数。
        uint32_t txDue[4]{};         ///< FC/FD/FB/FE分频产生的请求数。
        uint32_t txSubmitted[4]{};   ///< 实际成功提交DMA的包数，不等于发送完成数。
        uint32_t txBusyDropped[4]{}; ///< 请求遇忙后跳过的旧采样数，包类型仍可合并待发。
        uint32_t txErrors = 0;       ///< 空闲时发送提交失败次数。
    };
    EAppStatus Init(CCommunication &communication, const SSettings &settings);
    EAppStatus StartReceive(TickType_t now); ///< 接收任务开始时建立时基并启动传输。
    void ReceiveOnce(); ///< 先检查有效期，再解析缓存，最后更新有效状态。
    void TransmitOnce(uint32_t cycle); ///< cycle为从发送任务起始算起的1ms序号。
    SCommands GetCommands() const;
    CCommunication::SFeedback GetFeedback() const;
    SStatistics GetStatistics() const;
    void SetFeedback(const CCommunication::SFeedback &feedback); ///< 完整汇总接口，供单一汇总者使用。
    void SetGripperFeedback(const communication::SGripperFeedbackPack &feedback); ///< 只更新钩爪字段。
private:
    void OnPacket_(const CCommunication::SReceivedPacket &packet, TickType_t now);
    void OnTransportReset_(bool linkOffline);
    void UpdateTimeouts_(TickType_t now);
    CCommunication *communication_ = nullptr;
    SSettings settings_{};
    SCommands commands_{};
    CCommunication::SFeedback feedback_{};
    SStatistics statistics_{};
    bool triggerArmed_ = false, receivedAny_ = false;
    TickType_t lastRx_ = 0, startedAt_ = 0;
    uint8_t pendingTxMask_ = 0; ///< 只记录待发包类型，不缓存过期反馈值。
};
} // namespace my_engineer
#endif
