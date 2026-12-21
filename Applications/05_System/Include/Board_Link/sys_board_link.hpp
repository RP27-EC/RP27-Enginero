/**
 * @file sys_board_link.hpp
 * @brief 板间通信系统：业务包有效期、命令交接、反馈汇总和发送策略。
 * @details 接收任务逐包更新命令，控制任务消费快照并发布反馈，发送任务按分频提交。
 *          本类不创建任务，所有可调时间/分频由conf_communication.hpp统一赋值。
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
        uint32_t gimbalModeEdges = 0, gimbalEnableEdges = 0; ///< 逐包累计模式/使能跳变，重复值不增加。
        uint32_t gimbalEpoch = 0; ///< 每个云台使能/模式变化逐包累计，供低优先级任务识别同批中间跳变。
        uint32_t triggerEdges = 0; ///< 有效发射上升沿累计数，保留同批数据中的中间沿。
        TickType_t lastReceivedTick=0; ///< 最近有效包真实到达tick。
        uint32_t safetyEpoch=0; ///< 掉线/传输复位代数，重连不得续跑旧动作。
        uint32_t launcherEpoch=0; ///< 发射总使能边沿代数，保留同批中间变化。
        communication::ELinkStatus link = communication::ELinkStatus::RESET;
    };
    struct SStatistics {
        uint32_t rxFrames = 0, rxIgnored = 0; ///< 系统接受/拒绝的业务包数。
        uint32_t txDue[4]{};         ///< FC/FD/FB/FE分频产生的请求数。
        uint32_t txSubmitted[4]{};   ///< 实际成功提交DMA的包数，不等于发送完成数。
        uint32_t txBusyDropped[4]{}; ///< 请求遇忙后跳过的旧采样数，包类型仍可合并待发。
        uint32_t refereeEventsDropped = 0; ///< 裁判事件队列满时丢弃最旧事件累计数。
        uint32_t txErrors = 0;       ///< 空闲时发送提交失败次数。
    };
    /**
     * @brief 绑定通信模块并设置业务有效期和发送策略。
     * @details 检查超时、分频及相位，注册逐包和传输复位回调；不启动DMA，也不创建任务。
     * @return 绑定成功返回APP_OK，配置无效、重复初始化或回调绑定失败返回APP_ERROR。
     */
    EAppStatus Init(CCommunication &communication, const SSettings &settings);
    /**
     * @brief 建立接收时基并启动串口传输。
     * @details 由最高优先级接收任务首次调用，now单位tick，用于启动后尚无有效包时的离线判断。
     * @return 返回通信模块启动结果；尚未绑定通信对象时返回APP_ERROR。
     */
    EAppStatus StartReceive(TickType_t now); ///< 接收任务开始时建立时基并启动传输。
    /**
     * @brief 处理一个接收任务周期的缓存数据。
     * @details 解析前后均更新各包有效期；逐包回调更新命令和事件，避免其它类型包为旧命令续期。
     */
    void ReceiveOnce(); ///< 先检查有效期，再解析缓存，最后更新有效状态。
    /**
     * @brief 按调度分频提交最新反馈。
     * @details cycle为1ms周期序号；发送忙时只合并待发类型，空闲后取最新反馈重新编码，并统计请求、提交和遇忙次数。
     */
    void TransmitOnce(uint32_t cycle); ///< cycle为从发送任务起始算起的1ms序号。
    struct SRefereeEvent { communication::SRefereeInfoPack referee; uint32_t receivedMs = 0; };
    /**
     * @brief 按接收顺序取出一份待消费裁判包。
     * @details 在临界区内复制并弹出固定队列头项；仅在返回true时写入event，由发射任务循环调用。
     * @return 取得事件返回true，队列为空返回false。
     */
    bool TakeRefereeEvent(SRefereeEvent &event); ///< 发射任务消费全部0x02包；固定队列，不在ISR分配。
    /**
     * @brief 发布发射机构的0xFD反馈快照。
     * @details 仅在临界区内替换发射字段，保留云台、钩爪和链路反馈，供发送任务读取。
     */
    void SetLauncherFeedback(const communication::SLauncherFeedbackPack &feedback);
    /** @brief 仅发布0xFC云台字段；临界区保护，保留发射、钩爪与链路快照。 */
    void SetGimbalFeedback(const communication::SGimbalDualFeedbackPack &feedback);
    /**
     * @brief 取得板间业务的初始化配置。
     * @details 返回超时、发送分频和相位的副本；该配置在初始化后保持不变，不启动任何收发动作。
     * @return 当前业务配置副本。
     */
    SSettings GetSettings() const { return settings_; }
    /**
     * @brief 取得一致的业务命令快照。
     * @details 在短临界区内复制有效期标志、时间戳、各控制包和累计上升沿；消费侧仍须按自己的处理时刻检查有效期。
     * @return 当前命令副本。
     */
    SCommands GetCommands() const;
    /** @brief 输出前核对最新主板年龄及安全代数，旧周期计算结果不可跨掉线使用。 */
    bool IsMasterOnline(uint32_t epoch) const;
    /** @brief 核对快照的主板全局有效期；调用者仍须核对各类控制包有效期。 */
    bool IsMasterOnline(const SCommands &,TickType_t now) const;
    /**
     * @brief 取得当前汇总反馈快照。
     * @details 在临界区内复制各业务反馈，避免发送任务读取到结构更新一半的数据。
     * @return 当前反馈副本。
     */
    CCommunication::SFeedback GetFeedback() const;
    /**
     * @brief 取得通信业务统计快照。
     * @details 在临界区内复制接收、发送分频、提交失败及事件丢弃计数；不清零累计值。
     * @return 当前统计副本。
     */
    SStatistics GetStatistics() const;
    /**
     * @brief 整体替换汇总反馈快照。
     * @details 在临界区内复制完整反馈对象；调用者应为单一汇总者，多个机构独立发布时使用各自的局部接口。
     */
    void SetFeedback(const CCommunication::SFeedback &feedback); ///< 完整汇总接口，供单一汇总者使用。
    /**
     * @brief 发布钩爪的0xFB反馈快照。
     * @details 仅在临界区内替换钩爪字段，不覆盖发射和云台的数据。
     */
    void SetGripperFeedback(const communication::SGripperFeedbackPack &feedback); ///< 只更新钩爪字段。
private:
    /**
     * @brief 处理通信模块交付的一份解码业务包。
     * @details 在接收任务上下文更新命令、有效期与序号；逐包累计合法触发上升沿，裁判包另存入固定事件队列。
     */
    void OnPacket_(const CCommunication::SReceivedPacket &packet, TickType_t now);
    /**
     * @brief 响应串口错误或接收缓存溢出。
     * @details 撤销旧命令和触发重臂条件，清空待消费裁判事件；linkOffline为true时同时将链路状态置离线。
     */
    void OnTransportReset_(bool linkOffline);
    /**
     * @brief 按各类包独立的时限撤销过期命令。
     * @details now单位tick，采用无符号差值；控制过期时清使能和触发资格，整条链路无有效输入达到时限后标记离线。
     */
    void UpdateTimeouts_(TickType_t now);
    CCommunication *communication_ = nullptr;
    SSettings settings_{};
    SCommands commands_{};
    CCommunication::SFeedback feedback_{};
    SStatistics statistics_{};
    static constexpr size_t RefereeEventCapacity = 32;
    SRefereeEvent refereeEvents_[RefereeEventCapacity]{};
    size_t refereeHead_ = 0, refereeCount_ = 0;
    bool triggerArmed_ = false, receivedAny_ = false;
    TickType_t lastRx_ = 0, startedAt_ = 0;
    CCommunication::SStatistics previousTransport_{}; ///< 用差值归集独立错误事件。
    uint8_t pendingTxMask_ = 0; ///< 只记录待发包类型，不缓存过期反馈值。
};
} // namespace my_engineer
#endif
