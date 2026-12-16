/** @file sys_gripper.cpp
 * @brief 协议与机构之间的转换边界，钩爪模块无需知道0x03/0xFB包布局。
 */
#include "Core/sys_gripper.hpp"
namespace my_engineer {
using namespace communication;
EAppStatus CSystemGripper::Init(CModGripper &module, CSystemBoardLink &boardLink, uint32_t timeoutMs) {
    if (module_ || !pdMS_TO_TICKS(timeoutMs)) return APP_ERROR;
    module_ = &module;
    boardLink_ = &boardLink;
    commandTimeout_ = pdMS_TO_TICKS(timeoutMs);
    return APP_OK;
}
void CSystemGripper::Start(uint32_t nowMs) {
    if (module_) module_->Prepare(nowMs);
}
void CSystemGripper::Update(uint32_t nowMs, TickType_t nowTick) {
    if (!module_) return;
    const auto commands = boardLink_->GetCommands();
    CModGripper::SCommand command{};
    // 消费侧再核对时间戳，接收任务异常时不能只依赖旧快照中的valid位。
    command.valid = commands.valid[PKT_GRIPPER_CTRL] &&
        TickType_t(nowTick - commands.timestamp[PKT_GRIPPER_CTRL]) < commandTimeout_;
    command.enable = commands.gripper.gripper_enable;
    command.revision = commands.revision[PKT_GRIPPER_CTRL];
    command.hasMode = true;
    switch (commands.gripper.grapple_ctrl_mode) {
    case EGripperCtrlMode::NONE: command.mode = CModGripper::ECommandMode::NONE; break;
    case EGripperCtrlMode::WAIT: command.mode = CModGripper::ECommandMode::WAIT; break;
    case EGripperCtrlMode::FIND_STEP: command.mode = CModGripper::ECommandMode::FIND_STEP; break;
    default: command.hasMode = false; break; // 保留值不产生模式动作，使能和有效期仍生效。
    }
    module_->Update(command, nowMs);
    const auto info = module_->GetInfo();
    SGripperFeedbackPack feedback{};
    feedback.gripper_online = info.online[0] && info.online[1] ? 1 : 0;
    // 现有协议只有3态；禁用、初始化、归位和故障在协议上均映射为WAIT。
    switch (info.state) {
    case CModGripper::EState::FIND_STEP: feedback.gripper_state = EGripperState::FIND_STEP; break;
    case CModGripper::EState::CLIMBING: feedback.gripper_state = EGripperState::CLIMBING; break;
    default: feedback.gripper_state = EGripperState::WAIT; break;
    }
    boardLink_->SetGripperFeedback(feedback);
}
} // namespace my_engineer
