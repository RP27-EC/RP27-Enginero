/**
 * @file mod_gripper.cpp
 * @brief 双钩爪状态机：归位等待、寻找、挂住判断、拉升及失能处理。
 * @details 管理双侧归位、寻找、挂住及拉升；NONE保留当前动作，失能立即卸力。
 *          串口解析与反馈组帧由通信模块完成。
 */
#include "Chassis/mod_gripper.hpp"
#include "algo_other.hpp"
#include <cmath>

namespace my_engineer {
namespace {
// 单位换算是物理常量；可调目标、阈值和控制系数全部来自config。
constexpr float RAD_PER_DEG = 0.01745329251994329577f;
constexpr float DEG_PER_RAD = 57.29577951308232088f;
}

EAppStatus CModGripper::Init(CDevMtrDM_MIT &left, CDevMtrDM_MIT &right,
                            const SGripperConfig &config) {
    if (initialized_ || &left == &right || left.deviceStatus == APP_RESET ||
        right.deviceStatus == APP_RESET || !config.taskPeriodMs || !config.feedbackTimeoutMs ||
        !config.commandTimeoutMs || !config.enableWaitMs || !config.enableRetryMs ||
        !config.disableRetryMs || config.arriveToleranceRad <= 0 ||
        config.smoothingAlpha <= 0 || config.smoothingAlpha > 1 || config.snapToleranceDeg < 0)
        return APP_ERROR;
    motor_[0] = &left; motor_[1] = &right;
    for (size_t i = 0; i < 2; ++i) {
        // 使用当前设备量程核对动作参数，不覆盖conf_device中的CAN/ID/PMAX等配置。
        if (std::fabs(config.homeAngleDeg[i] * RAD_PER_DEG) > motor_[i]->get_q_max() ||
            std::fabs(config.climbAngleDeg[i] * RAD_PER_DEG) > motor_[i]->get_q_max() ||
            std::fabs(config.findSpeedRadS[i]) > motor_[i]->get_dq_max() ||
            std::fabs(config.positionTorqueNm[i]) > motor_[i]->get_tau_max() ||
            config.positionKp[i] < 0 || config.positionKp[i] > 500 ||
            config.positionKd[i] < 0 || config.positionKd[i] > 5 ||
            config.speedKd[i] <= 0 || config.speedKd[i] > 5 ||
            config.hangTorqueNm[i] <= 0 || config.releaseTorqueNm[i] < 0)
            return APP_ERROR;
    }
    config_ = config;
    initialized_ = true;
    return APP_OK;
}

CModGripper::SInfo CModGripper::GetInfo() const {
    taskENTER_CRITICAL();
    const auto copy = publishedInfo_;
    taskEXIT_CRITICAL();
    return copy;
}

void CModGripper::UpdateFeedback_(uint32_t nowMs) {
    for (size_t i = 0; i < 2; ++i) {
        // 不调用旧Heartbeat：它包含自动EnableMotor/ClearError，会与串口失能冲突。
        motor_[i]->Update();
        feedback_[i] = motor_[i]->GetFeedback();
        const auto &f = feedback_[i];
        // CAN ISR可能在本次调用开始后更新节点，快照取得后再取时钟，避免把刚收到的帧误判为过期。
        nowMs = HAL_GetTick();
        info_.online[i] = f.valid && uint32_t(nowMs - f.timestampMs) < config_.feedbackTimeoutMs;
        info_.angleDeg[i] = f.angleRad * DEG_PER_RAD;
        info_.speedRadS[i] = f.speedRadS;
        info_.torqueNm[i] = f.torqueNm;
        info_.motorStatus[i] = f.status;
        info_.feedbackTimestampMs[i] = f.timestampMs;
        // 在线只表示收到了新鲜反馈，故障单独判断；不把故障电机误报为无通信。
        motor_[i]->motorStatus = !info_.online[i] ? CDevMtr::EMotorStatus::OFFLINE :
            f.HasFault() ? CDevMtr::EMotorStatus::ERROR :
            std::fabs(f.speedRadS) < config_.stoppedSpeedRadS ? CDevMtr::EMotorStatus::STOP :
                                                            CDevMtr::EMotorStatus::RUNNING;
    }
}

void CModGripper::ClearHooks_() {
    info_.hooked[0] = info_.hooked[1] = false;
}

void CModGripper::Disable_(uint32_t nowMs, bool force) {
    if (!force && disableSent_ && uint32_t(nowMs - lastDisableMs_) < config_.disableRetryMs) return;
    // 先清除MIT刚度、阻尼和扭矩，再发送电机禁用；不保留WAIT的位置保持力。
    for (auto *motor : motor_) {
        motor->Control_MIT(0, 0, 0, 0, 0);
        if (motor->GetLastTransmitStatus() != APP_OK) ++info_.txErrors;
        motor->DisableMotor();
        if (motor->GetLastTransmitStatus() != APP_OK) ++info_.txErrors;
    }
    lastDisableMs_ = nowMs;
    disableSent_ = true;
}

bool CModGripper::Enable_(uint32_t nowMs) {
    bool success = true;
    for (auto *motor : motor_) {
        motor->EnableMotor();
        success &= motor->GetLastTransmitStatus() == APP_OK;
        // 反馈尚未确认时只发全零MIT，不下发位置/速度运动目标。
        motor->Control_MIT(0, 0, 0, 0, 0);
        success &= motor->GetLastTransmitStatus() == APP_OK;
    }
    lastEnableMs_ = nowMs;
    disableSent_ = false;
    return success;
}

void CModGripper::BeginEnable_(ECommandMode mode, uint32_t nowMs) {
    enabled_ = true;
    info_.fault = EFault::NONE;
    info_.state = EState::WAIT_FEEDBACK;
    ClearHooks_();
    findAfterHoming_ = mode == ECommandMode::FIND_STEP;
    previousMode_ = mode;
    enableStartedMs_ = nowMs;
    for (size_t i = 0; i < 2; ++i) enableBaselineSequence_[i] = feedback_[i].sequence;
    // 显式重新使能时才请求清除已知电机故障；正常运行不周期性清错。
    // 之后仍必须等待新反馈确认，不能靠本地清除旧故障码继续动作。
    for (size_t i = 0; i < 2; ++i) {
        if (!feedback_[i].valid || !feedback_[i].HasFault()) continue;
        motor_[i]->ClearError();
        if (motor_[i]->GetLastTransmitStatus() != APP_OK) {
            Fault_(EFault::CAN_TX_ERROR, nowMs);
            return;
        }
    }
    // 必须取得使能请求之后的新反馈，两台都在线后才开始归位。
    if (!Enable_(nowMs)) Fault_(EFault::CAN_TX_ERROR, nowMs);
}

void CModGripper::BeginHoming_() {
    ClearHooks_();
    info_.state = EState::HOMING;
    for (size_t i = 0; i < 2; ++i) nextAngleDeg_[i] = info_.angleDeg[i];
}

void CModGripper::BeginFind_() {
    ClearHooks_(); // 每一轮重新找台阶，不能继承上一次失败留下的单侧挂住标志。
    info_.state = EState::FIND_STEP;
}

void CModGripper::Fault_(EFault fault, uint32_t nowMs) {
    info_.state = EState::FAULT;
    info_.fault = fault;
    if (fault == EFault::CAN_TX_ERROR) ++info_.txErrors;
    findAfterHoming_ = false;
    ClearHooks_();
    Disable_(nowMs, true);
    // 故障锁存；需要主板明确下发enable=0，再enable=1，重新取得反馈并归位。
}

bool CModGripper::Position_(const float targetDeg[2]) {
    bool success = true;
    for (size_t i = 0; i < 2; ++i) {
        // 复用工程已有LowPassFilter；其alpha是旧值权重，因此这里传1-新值权重。
        nextAngleDeg_[i] = LowPassFilter(nextAngleDeg_[i], targetDeg[i], 1 - config_.smoothingAlpha);
        if (std::fabs(nextAngleDeg_[i] - targetDeg[i]) < config_.snapToleranceDeg)
            nextAngleDeg_[i] = targetDeg[i];
        info_.targetDeg[i] = nextAngleDeg_[i];
        motor_[i]->Control_MIT(config_.positionKp[i], config_.positionKd[i],
            nextAngleDeg_[i] * RAD_PER_DEG, 0, config_.positionTorqueNm[i]);
        success &= motor_[i]->GetLastTransmitStatus() == APP_OK;
    }
    return success;
}

bool CModGripper::Speed_() {
    bool success = true;
    for (size_t i = 0; i < 2; ++i) {
        // 双侧分别按配置速度搜索，双侧挂住标志都锁存后才转位置模式。
        motor_[i]->Control_MIT(0, config_.speedKd[i], 0, config_.findSpeedRadS[i], 0);
        success &= motor_[i]->GetLastTransmitStatus() == APP_OK;
    }
    return success;
}

bool CModGripper::Arrived_(const float targetDeg[2]) const {
    return std::fabs(info_.angleDeg[0] - targetDeg[0]) * RAD_PER_DEG < config_.arriveToleranceRad &&
           std::fabs(info_.angleDeg[1] - targetDeg[1]) * RAD_PER_DEG < config_.arriveToleranceRad;
}

void CModGripper::PublishInfo_() {
    taskENTER_CRITICAL();
    publishedInfo_ = info_;
    taskEXIT_CRITICAL();
}

void CModGripper::Update(const SCommand &command, uint32_t nowMs) {
    UpdateFeedback_(nowMs);
    nowMs = HAL_GetTick(); // 状态机计时采用本周期快照完成后的时刻。
    const bool valid = command.valid;
    if (!valid || !command.enable) {
        // 超时自动停机；显式enable=0才解除FAULT锁存，掉线不能自动解除已有故障。
        const bool changed = enabled_ || (valid && info_.state == EState::FAULT);
        enabled_ = false; findAfterHoming_ = false; previousMode_ = ECommandMode::NONE;
        ClearHooks_();
        if (info_.state != EState::FAULT || valid) {
            info_.state = EState::DISABLED;
            info_.fault = valid ? EFault::NONE : EFault::COMMAND_TIMEOUT;
        }
        Disable_(nowMs, changed);
        PublishInfo_();
        return;
    }
    if (info_.state == EState::FAULT) {
        Disable_(nowMs, false); PublishInfo_(); return;
    }
    const auto mode = command.mode;
    if (!enabled_) {
        commandRevision_ = command.revision;
        BeginEnable_(command.hasMode ? mode : ECommandMode::NONE, nowMs);
    } else if (commandRevision_ != command.revision) {
        commandRevision_ = command.revision;
        // 识别模式变化，不把500Hz重复FIND命令当成重新开始，避免拉升被反复打断。
        if (command.hasMode && mode != previousMode_) {
            previousMode_ = mode;
            switch (mode) {
            case ECommandMode::WAIT:
                findAfterHoming_ = false;
                if (info_.state != EState::WAIT_FEEDBACK) BeginHoming_();
                break;
            case ECommandMode::FIND_STEP:
                if (info_.state == EState::WAIT_FEEDBACK || info_.state == EState::HOMING)
                    findAfterHoming_ = true;
                else BeginFind_();
                break;
            default: break; // NONE不改变当前动作；System已将保留值转换为hasMode=false。
            }
        }
    }
    // 使能提交失败可能已经进入FAULT，下面不得继续执行任何运动命令。
    if (info_.state == EState::FAULT) { PublishInfo_(); return; }
    for (size_t i = 0; i < 2; ++i) {
        const bool confirmed = info_.state != EState::WAIT_FEEDBACK ||
                               feedback_[i].sequence != enableBaselineSequence_[i];
        if (confirmed && info_.online[i] && (feedback_[i].HasFault() || (info_.state != EState::WAIT_FEEDBACK && feedback_[i].status != 1))) {
            Fault_(EFault::MOTOR_FAULT, nowMs); PublishInfo_(); return;
        }
    }
    if (info_.state == EState::WAIT_FEEDBACK) {
        // 在线不等于已使能；必须两台均回报status=1且序号晚于本次使能请求，才可开始归位。
        const bool bothNew = info_.online[0] && info_.online[1] && feedback_[0].status == 1 && feedback_[1].status == 1 &&
            feedback_[0].sequence != enableBaselineSequence_[0] &&
            feedback_[1].sequence != enableBaselineSequence_[1];
        if (bothNew) BeginHoming_();
        else if (uint32_t(nowMs - enableStartedMs_) >= config_.enableWaitMs)
            Fault_(EFault::ENABLE_TIMEOUT, nowMs);
        else if (uint32_t(nowMs - lastEnableMs_) >= config_.enableRetryMs && !Enable_(nowMs))
            Fault_(EFault::CAN_TX_ERROR, nowMs);
        if (info_.state != EState::HOMING) { PublishInfo_(); return; }
    }
    if (!info_.online[0] || !info_.online[1]) {
        Fault_(EFault::FEEDBACK_TIMEOUT, nowMs); PublishInfo_(); return;
    }

    bool success = true;
    switch (info_.state) {
    case EState::HOMING:
        success = Position_(config_.homeAngleDeg);
        if (Arrived_(config_.homeAngleDeg)) {
            info_.state = EState::WAIT;
            if (findAfterHoming_) { findAfterHoming_ = false; BeginFind_(); }
        }
        break;
    case EState::WAIT:
        success = Position_(config_.homeAngleDeg);
        break;
    case EState::FIND_STEP:
        for (size_t i = 0; i < 2; ++i)
            if (std::fabs(info_.torqueNm[i]) > config_.hangTorqueNm[i]) info_.hooked[i] = true;
        if (info_.hooked[0] && info_.hooked[1]) {
            ClearHooks_();
            info_.state = EState::CLIMBING;
            for (size_t i = 0; i < 2; ++i) nextAngleDeg_[i] = info_.angleDeg[i];
            success = Position_(config_.climbAngleDeg);
        } else if (std::fabs(info_.angleDeg[0]) >= std::fabs(config_.findLimitDeg[0]) ||
                   std::fabs(info_.angleDeg[1]) >= std::fabs(config_.findLimitDeg[1])) {
            BeginHoming_();
            success = Position_(config_.homeAngleDeg);
        } else success = Speed_();
        break;
    case EState::CLIMBING:
        success = Position_(config_.climbAngleDeg);
        if (Arrived_(config_.climbAngleDeg) &&
            std::fabs(info_.torqueNm[0]) < config_.releaseTorqueNm[0] &&
            std::fabs(info_.torqueNm[1]) < config_.releaseTorqueNm[1]) BeginHoming_();
        break;
    default: break;
    }
    if (!success) Fault_(EFault::CAN_TX_ERROR, nowMs);
    PublishInfo_();
}

void CModGripper::Prepare(uint32_t nowMs) {
    // 初次运行先撤销可能残留的MIT输出，任务循环和调度时基由Tasks负责。
    Disable_(nowMs, true);
    PublishInfo_();
}
} // namespace my_engineer
