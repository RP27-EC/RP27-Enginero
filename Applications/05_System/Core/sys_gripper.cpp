/** @file sys_gripper.cpp
 * @brief 协议与机构之间的转换边界，钩爪模块无需知道0x03/0xFB包布局。
 */
#include "Core/sys_gripper.hpp"
#include "Core/sys_diagnostics.hpp"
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
    // 最高优先级RX可能在调用者读取nowTick后抢占；先取命令再取时钟，防止新时间戳减旧时刻回绕成超时。
    nowTick = xTaskGetTickCount();
    CModGripper::SCommand command{};
    // 消费侧再核对时间戳，接收任务异常时不能只依赖旧快照中的valid位。
    command.valid = boardLink_->IsMasterOnline(commands,nowTick)&&commands.valid[PKT_GRIPPER_CTRL] &&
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
    if(!boardLink_->IsMasterOnline(commands.safetyEpoch)) {
        command.valid=false;module_->Update(command,HAL_GetTick()); // 最终出口失链时立即补发零MIT与禁用。
    }
    const auto info = module_->GetInfo();
    for(size_t i=0;i<2;++i) {
        systemDiagnostics.ObserveOnline(ErrorAt(ESystemError::MOTOR_GRIPPER_L,i),info.online[i]);
        systemDiagnostics.Observe(ErrorAt(ESystemError::DM_FAULT_GRIPPER_L,i),(info.motorStatus[i]&8)!=0,info.online[i]);
        systemDiagnostics.Observe(ErrorAt(ESystemError::DM_ENABLE_GRIPPER_L,i),info.fault==CModGripper::EFault::ENABLE_TIMEOUT&&(!info.online[i]||info.motorStatus[i]!=1));
    }
    systemDiagnostics.Add(ESystemError::CAN3_TX,info.txErrors-previousTxErrors_);previousTxErrors_=info.txErrors;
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
