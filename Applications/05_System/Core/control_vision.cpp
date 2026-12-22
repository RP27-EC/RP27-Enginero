#include "Core.hpp"
#include "proc_common.hpp"

namespace my_engineer {

/**
 * @brief 键鼠和自定义控制器共用视觉按键，组合键一直屏蔽到松开
 */
void CSystemCore::UpdateVisionKeys_()
{
    const auto &key = SysRemote.remoteInfo.keyboard;
    const auto &rc = SysRemote.remoteInfo.remote;
    static bool lastZ = false, lastR = false;
    static uint32_t zTime = 0;
    const bool pressZ = key.key_Z && !lastZ;
    const bool pressR = key.key_R && !lastR;
    lastZ = key.key_Z;
    lastR = key.key_R;

    if (!key.key_S)maskS_ = false;
    if (!key.key_D)maskD_ = false;
    if (!key.key_R)maskR_ = false;

    if (!use_Controller_ && (rc.switch_L != 2 || rc.switch_R != 1)) {
        if (IsVisionArmActive_())StopVisionArm_(false);
        visionExchange.enabled = false;
        visionZ_ = false;
        return;
    }

    if (key.key_Ctrl && key.key_Shift) {
        visionZ_ = false;
        if (key.key_D) {
            maskD_ = true;
            if (visionExchange.enabled && IsVisionArmActive_())StopVisionArm_(false);
            visionExchange.enabled = false;
        }
        else if (key.key_S && !maskS_) {
            maskS_ = true;
            if (!visionExchange.enabled && !IsVisionArmActive_() && !presetActive_
                && currentAutoCtrlProcess_ == EAutoCtrlProcess::NONE) {
                visionExchange = {};
                visionExchange.enabled = true;
            }
        }
        return;
    }
    if (!visionExchange.enabled)return;

    // Shift+R 仅在视觉空闲时重置步骤，松开R后恢复Pitch2调节
    if (key.key_Shift && key.key_R) {
        maskR_ = true;
        visionZ_ = false;
        if (pressR && !IsVisionArmActive_() && !SysVision.IsBusy()) {
            visionExchange = {};
            visionExchange.enabled = true;
        }
        return;
    }

    if (IsVisionArmActive_()) {
        visionZ_ = false;
        if (key.key_Ctrl && key.key_Z && visionArmState_ != EVisionArmState::SYNC)StopVisionArm_(false);
        else if (pressR && !key.key_Ctrl && !key.key_Shift && visionArmState_ != EVisionArmState::SYNC) {
            maskR_ = true;
            StopVisionArm_(false, true);
        }
        return;
    }

    // 单按Z松开后才发送，排除Z+X切换和Z+鼠标调整Roll
    if (pressZ) {
        visionZ_ = true;
        zTime = HAL_GetTick();
    }
    if (key.key_X || key.key_Ctrl || key.key_Shift || key.key_R || key.mouse_L || key.mouse_R)visionZ_ = false;
    if (visionZ_ && !key.key_Z) {
        visionZ_ = false;
        if (HAL_GetTick() - zTime <= 300)StartVisionArm_();
    }
}

void CSystemCore::StartVisionArm_()
{
    if (!parm_ || !parm_->armInfo.isModuleAvailable || parm_->armCmd.isAutoCtrl)return;
    if (SysRemote.systemStatus != APP_OK || SysRemote.ResetFlag)return;
    if (!visionExchange.next || SysVision.IsBusy() || visionCancel_.load())return;

    visionGeneration_ = SysVision.GetPlanInfo().generation;
    if (SysVision.SendStep(visionExchange.next) != APP_OK)return;

    visionExchange.current = visionExchange.next;
    visionExchange.state[visionExchange.current - 1] = EVisionStep::RUNNING;
    visionArmState_ = EVisionArmState::PLANNING;
    visionIdx_ = 0xFFFF;
    visionInterpolating_ = false;
    visionTime_ = HAL_GetTick();
    parm_->armCmd.isAutoCtrl = true;
    SysControllerLink.robotInfo.controlled_by_controller = false;
    ReadArmjoint(*parm_, visionOutput_);
    WriteArmjoint(*parm_, visionOutput_);
}

/**
 * @brief 完成或打断时保持实测姿态。运动中主动打断后由操作手补完本步
 */
void CSystemCore::StopVisionArm_(bool done, bool interrupted)
{
    if (visionArmState_ == EVisionArmState::IDLE)return;
    if (visionArmState_ != EVisionArmState::SYNC) {
        if (!done && SysVision.IsBusy())SysVision.SendAbort();
        const auto step = visionExchange.current;
        visionExchange.state[step - 1] = done ? EVisionStep::DONE : EVisionStep::FAILED;
        if (done || (interrupted && visionArmState_ == EVisionArmState::MOVING))
            visionExchange.next = step == 5 ? 0 : step + 1;
    }

    ReadArmjoint(*parm_, visionOutput_);
    WriteArmjoint(*parm_, visionOutput_);
    visionInterpolating_ = false;
    visionArmState_ = EVisionArmState::IDLE;
    parm_->armCmd.isAutoCtrl = false;
    if (use_Controller_ && !visionCancel_.load() && SysRemote.systemStatus == APP_OK && parm_->armInfo.isModuleAvailable)
        SyncControllerArm_();
}

void CSystemCore::SyncControllerArm_()
{
    visionArmState_ = EVisionArmState::SYNC;
    visionTime_ = syncTime_ = HAL_GetTick();
    parm_->armCmd.isAutoCtrl = true;
    SysControllerLink.robotInfo.controlled_by_controller = false;
}

bool CSystemCore::CheckVisionTarget_(const float_t* q) const
{
    if (parm_->should_limit_yaw && (q[J::J_YAW] < -12.f || q[J::J_YAW] > 6.f))return false;
    return q[J::J_YAW] >= ARM_YAW_PHYSICAL_RANGE_MIN && q[J::J_YAW] <= ARM_YAW_PHYSICAL_RANGE_MAX
        && q[J::J_P1] >= ARM_PITCH1_PHYSICAL_RANGE_MIN && q[J::J_P1] <= ARM_PITCH1_PHYSICAL_RANGE_MAX
        && q[J::J_P2] >= ARM_PITCH2_PHYSICAL_RANGE_MIN && q[J::J_P2] <= ARM_PITCH2_PHYSICAL_RANGE_MAX
        && q[J::J_P2] <= q[J::J_P1] + ARM_P2_MAX_WHEN_P1_MIN
        && q[J::J_ROLL] >= ARM_ROLL_PHYSICAL_RANGE_MIN && q[J::J_ROLL] <= ARM_ROLL_PHYSICAL_RANGE_MAX
        && q[J::J_ENDP] >= ARM_END_PITCH_PHYSICAL_RANGE_MIN && q[J::J_ENDP] <= ARM_END_PITCH_PHYSICAL_RANGE_MAX
        && q[J::J_ENDR] >= ARM_END_ROLL_PHYSICAL_RANGE_MIN && q[J::J_ENDR] <= ARM_END_ROLL_PHYSICAL_RANGE_MAX;
}

void CSystemCore::ControlFromVision_()
{
    if (!IsVisionArmActive_())return;
    if (visionCancel_.load() || SysRemote.systemStatus != APP_OK || !parm_->armInfo.isModuleAvailable) {
        use_Controller_ = false;
        parm_->armCmd.isCustomCtrl = false;
        StopVisionArm_(false);
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (visionArmState_ == EVisionArmState::SYNC) {
        // 自定义控制器只跟随五轴，Roll沿用图传控制器方向
        const auto &arm = SysControllerLink.controllerInfo.arm;
        const auto &info = parm_->armInfo;
        if (!use_Controller_ || !SysControllerLink.IsControllerOnline() || now - visionTime_ >= 2000) {
            use_Controller_ = false;
            parm_->armCmd.isCustomCtrl = false;
            StopVisionArm_(false);
            return;
        }
        if (fabsf(arm.yaw - info.angle_Yaw) > 3.f || fabsf(arm.pitch1 - info.angle_Pitch1) > 3.f
            || fabsf(arm.pitch2 - info.angle_Pitch2) > 3.f || fabsf(-arm.roll - info.angle_Roll) > 3.f
            || fabsf(arm.pitch_end - info.angle_end_pitch) > 3.f)syncTime_ = now;

        if (now - syncTime_ >= 50) {
            syncControllerArm_ = true;
            parm_->armCmd.isAutoCtrl = false;
            visionArmState_ = EVisionArmState::IDLE;
        }
        return;
    }

    const auto plan = SysVision.GetPlanInfo();
    const uint32_t timeout = visionArmState_ == EVisionArmState::PLANNING ? 15000 : 5000;
    if (!SysVision.IsOnline() || SysVision.HasRxFault() || (!visionInterpolating_ && now - visionTime_ > timeout)) {
        StopVisionArm_(false);
        return;
    }
    if (plan.generation == visionGeneration_)return;
    if (plan.isPlanFail || plan.isStepDone) {
        StopVisionArm_(plan.isStepDone && plan.step == visionExchange.current && !plan.isPlanFail);
        return;
    }

    if (!visionInterpolating_) {
        CSystemVision::STrajPoint point{};
        if (!SysVision.ReadTrajPoint(point))return;
        if (point.generation != plan.generation)return;

        float_t target[J::COUNT];
        for (int i = 0; i < J::COUNT; i++)target[i] = rad2deg(point.joints[i]);
        if (!CheckVisionTarget_(target)) {
            StopVisionArm_(false);
            return;
        }

        // 上位机最短发点间隔20ms，六轴按耗时最长的轴同步插值
        uint32_t period = 20;
        constexpr float_t speed[J::COUNT] = {90.f, 60.f, 80.f, 120.f, 120.f, 60.f};
        for (int i = 0; i < J::COUNT; i++) {
            const auto ticks = uint32_t(ceilf(fabsf(target[i] - visionOutput_[i]) * 1000.f / speed[i]));
            period = std::max(period, ticks);
        }
        for (int i = 0; i < J::COUNT; i++) {
            visionInterp_[i].setPeriod(period);
            visionInterp_[i].setTarget(visionOutput_[i], target[i]);
        }
        visionIdx_ = point.idx;
        visionInterpolating_ = true;
        visionArmState_ = EVisionArmState::MOVING;
    }

    for (int i = 0; i < J::COUNT; i++)visionOutput_[i] = visionInterp_[i].update();
    if (!CheckVisionTarget_(visionOutput_)) {
        StopVisionArm_(false);
        return;
    }
    // 系统任务可能在取点后取消轨迹，写目标和登记完成序号时再次核对控制权
    taskENTER_CRITICAL();
    if (!visionCancel_.load() && SysVision.IsStepActive(visionExchange.current)) {
        WriteArmjoint(*parm_, visionOutput_);
        if (visionInterp_[0].isFinished()) {
            visionInterpolating_ = false;
            visionTime_ = now;
            SysVision.FinishTrajPoint(visionIdx_);
        }
    }
    taskEXIT_CRITICAL();
}

} // namespace my_engineer
