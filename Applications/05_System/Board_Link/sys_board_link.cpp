/** @file sys_board_link.cpp
 * @brief 通信业务协调；线缆编解码仍由Communication模块完成。
 */
#include "Board_Link/sys_board_link.hpp"
#include <cmath>
#include "Core/sys_diagnostics.hpp"
namespace my_engineer {
using namespace communication;
/**
 * @brief 绑定通信模块并设置业务有效期和发送策略。
 * @details 检查超时、分频及相位，注册逐包和传输复位回调；不启动DMA，也不创建任务。
 * @return 绑定成功返回APP_OK，配置无效、重复初始化或回调绑定失败返回APP_ERROR。
 */
EAppStatus CSystemBoardLink::Init(CCommunication &communication, const SSettings &settings) {
    if (communication_ || !settings.controlTimeout || !settings.refereeTimeout ||
        !settings.linkTimeout || !settings.gripperTimeout) return APP_ERROR;
    for (size_t i = 0; i < 4; ++i)
        if (!settings.txDivider[i] || settings.txPhase[i] >= settings.txDivider[i]) return APP_ERROR;
    if (communication.SetCallbacks(
        [this](const CCommunication::SReceivedPacket &packet, TickType_t now) { OnPacket_(packet, now); },
        [this](bool offline) { OnTransportReset_(offline); }) != APP_OK) return APP_ERROR;
    settings_ = settings;
    communication_ = &communication;
    return APP_OK;
}
/**
 * @brief 建立接收时基并启动串口传输。
 * @details 由最高优先级接收任务首次调用，now单位tick，用于启动后尚无有效包时的离线判断。
 * @return 返回通信模块启动结果；尚未绑定通信对象时返回APP_ERROR。
 */
EAppStatus CSystemBoardLink::StartReceive(TickType_t now) {
    startedAt_ = now;
    return communication_ ? communication_->StartReceive() : APP_ERROR;
}
/** @brief 以实际DMA到达时刻核对主板许可，不依赖RX任务是否已执行超时轮询。 */
bool CSystemBoardLink::IsMasterOnline(const SCommands &c,TickType_t now) const {
    return c.link==ELinkStatus::ONLINE&&TickType_t(now-c.lastReceivedTick)<settings_.linkTimeout;
}
/** @brief 最终发送前校验最新会话，RX复位或中途掉线将使旧代数失效。 */
bool CSystemBoardLink::IsMasterOnline(uint32_t epoch) const {
    const auto c=GetCommands();return c.safetyEpoch==epoch&&IsMasterOnline(c,xTaskGetTickCount());
}
CSystemBoardLink::SCommands CSystemBoardLink::GetCommands() const {
    taskENTER_CRITICAL();
    const auto copy = commands_;
    taskEXIT_CRITICAL();
    return copy;
}
/**
 * @brief 取得当前汇总反馈快照。
 * @details 在临界区内复制各业务反馈，避免发送任务读取到结构更新一半的数据。
 * @return 当前反馈副本。
 */
CCommunication::SFeedback CSystemBoardLink::GetFeedback() const {
    taskENTER_CRITICAL();
    const auto copy = feedback_;
    taskEXIT_CRITICAL();
    return copy;
}
CSystemBoardLink::SStatistics CSystemBoardLink::GetStatistics() const {
    taskENTER_CRITICAL();
    const auto copy = statistics_;
    taskEXIT_CRITICAL();
    return copy;
}
/**
 * @brief 整体替换汇总反馈快照。
 * @details 在临界区内复制完整反馈对象；调用者应为单一汇总者，多个机构独立发布时使用各自的局部接口。
 */
void CSystemBoardLink::SetFeedback(const CCommunication::SFeedback &feedback) {
    taskENTER_CRITICAL();
    feedback_ = feedback;
    taskEXIT_CRITICAL();
}
/**
 * @brief 按接收顺序取出一份待消费裁判包。
 * @details 在临界区内复制并弹出固定队列头项；仅在返回true时写入event，由发射任务循环调用。
 * @return 取得事件返回true，队列为空返回false。
 */
bool CSystemBoardLink::TakeRefereeEvent(SRefereeEvent &event) {
    taskENTER_CRITICAL();
    if (!refereeCount_) { taskEXIT_CRITICAL(); return false; }
    event = refereeEvents_[refereeHead_];
    refereeHead_ = (refereeHead_ + 1) % RefereeEventCapacity; --refereeCount_;
    taskEXIT_CRITICAL(); return true;
}
/** @brief 原子替换云台反馈字段；两套机构内部许可分别判断，协议总使能反馈为至少一套实际运行。 */
void CSystemBoardLink::SetGimbalFeedback(const SGimbalDualFeedbackPack &feedback) {
    taskENTER_CRITICAL();feedback_.gimbal=feedback;taskEXIT_CRITICAL();
}
/**
 * @brief 发布发射机构的0xFD反馈快照。
 * @details 仅在临界区内替换发射字段，保留云台、钩爪和链路反馈，供发送任务读取。
 */
void CSystemBoardLink::SetLauncherFeedback(const SLauncherFeedbackPack &feedback) {
    taskENTER_CRITICAL(); feedback_.launcher = feedback; taskEXIT_CRITICAL();
}
/**
 * @brief 发布钩爪的0xFB反馈快照。
 * @details 仅在临界区内替换钩爪字段，不覆盖发射和云台的数据。
 */
void CSystemBoardLink::SetGripperFeedback(const SGripperFeedbackPack &feedback) {
    // 控制任务只替换自己的反馈字段，不覆盖云台和发射的快照。
    taskENTER_CRITICAL();
    feedback_.gripper = feedback;
    taskEXIT_CRITICAL();
}
/**
 * @brief 处理通信模块交付的一份解码业务包。
 * @details 在接收任务上下文更新命令、有效期与序号；逐包累计合法触发上升沿，裁判包另存入固定事件队列。
 */
void CSystemBoardLink::OnPacket_(const CCommunication::SReceivedPacket &packet, TickType_t now) {
    const uint8_t id = packet.packetID;
    if (id >= PKT_COUNT) { ++statistics_.rxIgnored; return; }
    const TickType_t ttl=id==PKT_REFEREE_INFO?settings_.refereeTimeout:id==PKT_GRIPPER_CTRL?settings_.gripperTimeout:settings_.controlTimeout;
    if(TickType_t(xTaskGetTickCount()-now)>=ttl||TickType_t(xTaskGetTickCount()-now)>=settings_.linkTimeout){++statistics_.rxIgnored;return;}
    taskENTER_CRITICAL();
    switch (id) {
    case PKT_CTRL_LAUNCHER: {
        const bool previous = commands_.launcher.trigger_cmd;
        if(commands_.launcher.launcher_enable!=packet.launcher.launcher_enable)++commands_.launcherEpoch;
        commands_.launcher = packet.launcher;
        const auto &c = commands_.launcher;
        // 初始或超时后先见低电平才接受新上升沿。逐包执行，避免同一DMA批次丢沿。
        if (!c.trigger_cmd) triggerArmed_ = true;
        if (triggerArmed_ && !previous && c.trigger_cmd && c.launcher_enable && c.feed_mode)
            ++commands_.triggerEdges;
        break;
    }
    case PKT_GIMBAL_CTRL:
        if (!std::isfinite(packet.gimbal.yaw_rad) || !std::isfinite(packet.gimbal.pitch_rad)) {
            commands_.valid[id] = false;
            commands_.gimbal.gimbal_enable = false;
            taskEXIT_CRITICAL();
            ++statistics_.rxIgnored;systemDiagnostics.Add(ESystemError::INVALID_TARGET);
            return;
        }
        if(commands_.gimbal.gimbal_enable!=packet.gimbal.gimbal_enable)++commands_.gimbalEnableEdges;
        if(commands_.gimbal.ctrl_mode!=packet.gimbal.ctrl_mode)++commands_.gimbalModeEdges;
        if(!commands_.valid[id] || commands_.gimbal.gimbal_enable!=packet.gimbal.gimbal_enable || commands_.gimbal.ctrl_mode!=packet.gimbal.ctrl_mode)
            ++commands_.gimbalEpoch;
        commands_.gimbal = packet.gimbal;
        break;
    case PKT_REFEREE_INFO:
        commands_.referee = packet.referee;
        if (refereeCount_ == RefereeEventCapacity) {
            refereeHead_ = (refereeHead_ + 1) % RefereeEventCapacity;
            --refereeCount_; ++statistics_.refereeEventsDropped;
        }
        refereeEvents_[(refereeHead_ + refereeCount_) % RefereeEventCapacity] = {packet.referee, packet.receivedMs};
        ++refereeCount_;
        break;
    case PKT_GRIPPER_CTRL: commands_.gripper = packet.gripper; break;
    default: break;
    }
    commands_.timestamp[id] = now;
    commands_.valid[id] = true;
    ++commands_.revision[id];
    receivedAny_ = true;lastRx_=now;commands_.lastReceivedTick=now;
    commands_.link = ELinkStatus::ONLINE;
    taskEXIT_CRITICAL();
    ++statistics_.rxFrames;
}
/**
 * @brief 响应串口错误或接收缓存溢出。
 * @details 撤销旧命令和触发重臂条件，清空待消费裁判事件；linkOffline为true时同时将链路状态置离线。
 */
void CSystemBoardLink::OnTransportReset_(bool linkOffline) {
    // 传输层只报告缓存/串口事件，命令撤销及链路状态由系统决定。
    taskENTER_CRITICAL();
    for (auto &valid : commands_.valid) valid = false;
    ++commands_.safetyEpoch;
    refereeHead_ = refereeCount_ = 0; // 传输复位丢弃尚未消费的旧采样。
    commands_.launcher = {}; commands_.gimbal.gimbal_enable = false;
    commands_.referee = {}; commands_.gripper = {}; triggerArmed_ = false;
    commands_.link=ELinkStatus::OFFLINE; // 溢出也撤销全局许可，等待新的完整有效命令。
    (void)linkOffline;
    taskEXIT_CRITICAL();
}
/**
 * @brief 按各类包独立的时限撤销过期命令。
 * @details now单位tick，采用无符号差值；控制过期时清使能和触发资格，整条链路无有效输入达到时限后标记离线。
 */
void CSystemBoardLink::UpdateTimeouts_(TickType_t now) {
    taskENTER_CRITICAL();
    for (size_t i = 0; i < PKT_COUNT; ++i) {
        const TickType_t timeout = i == PKT_REFEREE_INFO ? settings_.refereeTimeout :
                                  i == PKT_GRIPPER_CTRL ? settings_.gripperTimeout : settings_.controlTimeout;
        if (commands_.valid[i]&&TickType_t(now-commands_.timestamp[i])>=timeout) {
            commands_.valid[i]=false;systemDiagnostics.Add(ErrorAt(ESystemError::CTRL_LAUNCHER_TIMEOUT,i));
        }
    }
    // 每类包独立续期；仅裁判包持续到来不能让钩爪或云台继续使用旧控制。
    if ((receivedAny_ && TickType_t(now - lastRx_) >= settings_.linkTimeout) ||
        (!receivedAny_ && TickType_t(now - startedAt_) >= settings_.linkTimeout))
        {
            if(commands_.link==ELinkStatus::ONLINE) {
                ++commands_.safetyEpoch;for(auto &valid:commands_.valid)valid=false;
                refereeHead_=refereeCount_=0;
            }
            commands_.link=ELinkStatus::OFFLINE;
        }
    systemDiagnostics.ObserveOnline(ESystemError::MASTER_OFFLINE,commands_.link==ELinkStatus::ONLINE);
    if (!commands_.valid[0]) { commands_.launcher = {}; triggerArmed_ = false; }
    if (!commands_.valid[1]) commands_.gimbal.gimbal_enable = false;
    if (!commands_.valid[2]) commands_.referee = {};
    if (!commands_.valid[3]) commands_.gripper = {};
    taskEXIT_CRITICAL();
}
/**
 * @brief 处理一个接收任务周期的缓存数据。
 * @details 解析前后均更新各包有效期；逐包回调更新命令和事件，避免其它类型包为旧命令续期。
 */
void CSystemBoardLink::ReceiveOnce() {
    if (!communication_) return;
    systemDiagnostics.ProcessClear();
    UpdateTimeouts_(xTaskGetTickCount());
    communication_->ReceiveOnce();UpdateTimeouts_(xTaskGetTickCount());
    const auto t=communication_->GetStatistics();
    systemDiagnostics.Add(ESystemError::UART10_ERROR,t.uartErrorEvents-previousTransport_.uartErrorEvents);
    systemDiagnostics.Add(ESystemError::UART10_OVERFLOW,t.rxOverflowEvents-previousTransport_.rxOverflowEvents);
    systemDiagnostics.Add(ESystemError::UART10_HEADER,t.rxInvalidHeaders-previousTransport_.rxInvalidHeaders);
    previousTransport_=t;
}
/**
 * @brief 按调度分频提交最新反馈。
 * @details cycle为1ms周期序号；发送忙时只合并待发类型，空闲后取最新反馈重新编码，并统计请求、提交和遇忙次数。
 */
void CSystemBoardLink::TransmitOnce(uint32_t cycle) {
    if (!communication_) return;
    uint8_t due = 0;
    for (size_t i = 0; i < 4; ++i) {
        if (cycle % settings_.txDivider[i] == settings_.txPhase[i]) {
            due |= uint8_t(1U << i);
            ++statistics_.txDue[i];
        }
    }
    // 忙时合并类型而非旧payload，避免固定相位让某类包永久发不出去。
    pendingTxMask_ |= due;
    if (!pendingTxMask_) return;
    if (!communication_->IsTxIdle()) {
        for (size_t i = 0; i < 4; ++i) if (due & (1U << i)) ++statistics_.txBusyDropped[i];
        return;
    }
    auto feedback = GetFeedback();
    const auto commands = GetCommands();
    feedback.receivedMask = 0;
    for (size_t i = 0; i < PKT_COUNT; ++i) feedback.receivedMask |= uint8_t(commands.valid[i]) << i;
    feedback.link = commands.link;
    const uint8_t sending = pendingTxMask_;
    if (communication_->TransmitFeedback(feedback, sending) != APP_OK) {
        ++statistics_.txErrors;systemDiagnostics.Add(ESystemError::UART10_TX);
        return;
    }
    pendingTxMask_ &= uint8_t(~sending);
    for (size_t i = 0; i < 4; ++i) if (sending & (1U << i)) ++statistics_.txSubmitted[i];
}
} // namespace my_engineer
