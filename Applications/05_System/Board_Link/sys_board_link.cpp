/** @file sys_board_link.cpp
 * @brief 通信业务协调；线缆编解码仍由Communication模块完成。
 */
#include "Board_Link/sys_board_link.hpp"
#include <cmath>
namespace my_engineer {
using namespace communication;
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
EAppStatus CSystemBoardLink::StartReceive(TickType_t now) {
    startedAt_ = now;
    return communication_ ? communication_->StartReceive() : APP_ERROR;
}
CSystemBoardLink::SCommands CSystemBoardLink::GetCommands() const {
    taskENTER_CRITICAL();
    const auto copy = commands_;
    taskEXIT_CRITICAL();
    return copy;
}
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
void CSystemBoardLink::SetFeedback(const CCommunication::SFeedback &feedback) {
    taskENTER_CRITICAL();
    feedback_ = feedback;
    taskEXIT_CRITICAL();
}
void CSystemBoardLink::SetGripperFeedback(const SGripperFeedbackPack &feedback) {
    // 控制任务只替换自己的反馈字段，不覆盖云台和发射的快照。
    taskENTER_CRITICAL();
    feedback_.gripper = feedback;
    taskEXIT_CRITICAL();
}
void CSystemBoardLink::OnPacket_(const CCommunication::SReceivedPacket &packet, TickType_t now) {
    const uint8_t id = packet.packetID;
    if (id >= PKT_COUNT) { ++statistics_.rxIgnored; return; }
    taskENTER_CRITICAL();
    switch (id) {
    case PKT_CTRL_LAUNCHER: {
        const bool previous = commands_.launcher.trigger_cmd;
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
            ++statistics_.rxIgnored;
            return;
        }
        commands_.gimbal = packet.gimbal;
        break;
    case PKT_REFEREE_INFO: commands_.referee = packet.referee; break;
    case PKT_GRIPPER_CTRL: commands_.gripper = packet.gripper; break;
    default: break;
    }
    commands_.timestamp[id] = now;
    commands_.valid[id] = true;
    ++commands_.revision[id];
    receivedAny_ = true; lastRx_ = now;
    commands_.link = ELinkStatus::ONLINE;
    taskEXIT_CRITICAL();
    ++statistics_.rxFrames;
}
void CSystemBoardLink::OnTransportReset_(bool linkOffline) {
    // 传输层只报告缓存/串口事件，命令撤销及链路状态由系统决定。
    taskENTER_CRITICAL();
    for (auto &valid : commands_.valid) valid = false;
    commands_.launcher = {}; commands_.gimbal.gimbal_enable = false;
    commands_.referee = {}; commands_.gripper = {}; triggerArmed_ = false;
    if (linkOffline) commands_.link = ELinkStatus::OFFLINE;
    taskEXIT_CRITICAL();
}
void CSystemBoardLink::UpdateTimeouts_(TickType_t now) {
    taskENTER_CRITICAL();
    for (size_t i = 0; i < PKT_COUNT; ++i) {
        const TickType_t timeout = i == PKT_REFEREE_INFO ? settings_.refereeTimeout :
                                  i == PKT_GRIPPER_CTRL ? settings_.gripperTimeout : settings_.controlTimeout;
        if (commands_.valid[i] && TickType_t(now - commands_.timestamp[i]) >= timeout)
            commands_.valid[i] = false;
    }
    // 每类包独立续期；仅裁判包持续到来不能让钩爪或云台继续使用旧控制。
    if ((receivedAny_ && TickType_t(now - lastRx_) >= settings_.linkTimeout) ||
        (!receivedAny_ && TickType_t(now - startedAt_) >= settings_.linkTimeout))
        commands_.link = ELinkStatus::OFFLINE;
    if (!commands_.valid[0]) { commands_.launcher = {}; triggerArmed_ = false; }
    if (!commands_.valid[1]) commands_.gimbal.gimbal_enable = false;
    if (!commands_.valid[2]) commands_.referee = {};
    if (!commands_.valid[3]) commands_.gripper = {};
    taskEXIT_CRITICAL();
}
void CSystemBoardLink::ReceiveOnce() {
    if (!communication_) return;
    UpdateTimeouts_(xTaskGetTickCount());
    communication_->ReceiveOnce();
    UpdateTimeouts_(xTaskGetTickCount());
}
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
        ++statistics_.txErrors;
        return;
    }
    pendingTxMask_ &= uint8_t(~sending);
    for (size_t i = 0; i < 4; ++i) if (sending & (1U << i)) ++statistics_.txSubmitted[i];
}
} // namespace my_engineer
