/** @file sys_shoot.cpp @brief 主板命令→机构许可，逐包弹速去重→统计，机构反馈→0xFD。 */
#include "Core/sys_shoot.hpp"
namespace my_engineer {
using namespace communication;
/**
 * @brief 绑定发射机构、板间链路和三台M3508设备。
 * @details 保存已注册对象并建立唯一的CAN 0x200发送节点；要求三台电机位于同一CAN接口，不创建新电机或任务。
 * @return 绑定成功返回APP_OK；重复初始化或CAN接口不一致返回APP_ERROR。
 */
EAppStatus CSystemShoot::Init(CModFriction &f, CModDial &d, CSystemBoardLink &link,
                             CDevMtrM3508 &left, CDevMtrM3508 &right, CDevMtrM3508 &dial) {
    if (link_ || left.GetCanInterfaceID() != right.GetCanInterfaceID() || left.GetCanInterfaceID() != dial.GetCanInterfaceID()) return APP_ERROR;
    friction_ = &f; dial_ = &d; link_ = &link;
    motors_[0] = &left; motors_[1] = &right; motors_[2] = &dial;
    tx_.InitTxNode(left.GetCanInterfaceID(), 0x200, CInfCAN::ECanFrameType::DATA, CInfCAN::ECanFrameDlc::DLC_8);
    return APP_OK;
}
/**
 * @brief 在同一CAN帧中提交三个发射电机的电流。
 * @details left/right/dial单位为M3508电流原始码；按设备ID填槽，未使用槽位置0，记录实际提交结果及累计失败数。
 */
void CSystemShoot::SubmitCurrents(int16_t left, int16_t right, int16_t dial) {
    uint8_t frame[8]{}; // ID3槽位始终0；同一帧汇总三个电机，禁止三个节点相互覆盖。
    motors_[0]->FillCanTxBuffer(frame, left); motors_[1]->FillCanTxBuffer(frame, right); motors_[2]->FillCanTxBuffer(frame, dial);
    tx_.Transmit(frame); info.lastTxStatus = tx_.lastTxStatus;
    if (info.lastTxStatus != APP_OK) ++info.txErrors;
}
/**
 * @brief 建立发射任务启动基准并发送零电流。
 * @details 先消费当前上升沿计数，再为三个电机提交全零0x200帧；不执行已有命令对应的发射。
 */
void CSystemShoot::Start() {
    if (!link_) return;
    dial_->SetTriggerBaseline(link_->GetCommands().triggerEdges);
    SubmitCurrents(0, 0, 0);
}
/**
 * @brief 完成一次主板命令与发射机构之间的协调。
 * @details 取得命令及电机快照后重新读取时钟，检查有效期及主板剩余热量门槛，逐包识别新弹速，调用机构控制并汇总电流及0xFD反馈；由发射任务每1ms调用。
 * @param nowMs 调用时的HAL毫秒时刻；取得反馈快照后内部重新读取，用于处理任务抢占。
 * @param nowTick 调用时的FreeRTOS节拍；取得快照后内部刷新，用于控制包和裁判包有效期判断。
 */
void CSystemShoot::Update(uint32_t nowMs, TickType_t nowTick) {
    if (!link_) return;
    const auto p = ReadTuning(shootConfig);
    const auto settings = link_->GetSettings();
    const auto commands = link_->GetCommands();
    CDevMtrM3508::SFeedback m[3];
    for (size_t i = 0; i < 3; ++i) {
        motors_[i]->Update(); m[i] = motors_[i]->GetFeedback();
    }
    // RX优先级更高，可能在本函数中间抢占并发布下一ms的新反馈。
    // 先取数据快照，再取检查时刻，避免新时间戳减旧now产生无符号回绕而误报离线。
    nowMs = HAL_GetTick(); nowTick = xTaskGetTickCount();
    info.commandValid = commands.valid[PKT_CTRL_LAUNCHER] &&
        TickType_t(nowTick - commands.timestamp[PKT_CTRL_LAUNCHER]) < settings.controlTimeout;
    info.refereeValid = commands.valid[PKT_REFEREE_INFO] &&
        TickType_t(nowTick - commands.timestamp[PKT_REFEREE_INFO]) < settings.refereeTimeout;
    info.enable = info.commandValid && commands.launcher.launcher_enable;
    info.feedMode = commands.launcher.feed_mode;
    // 主板是剩余热量的唯一来源：重复包不扣热、不加热，也不使用cooling_rate推算新额度。
    info.remainingHeat = commands.referee.remaining_heat;
    info.coolingRate = commands.referee.cooling_rate;
    info.allowedShootCount = commands.referee.allowed_shoot_count;
    info.heatAllowed = info.refereeValid && p.heat.minimumRemainingHeat > 0 &&
        info.remainingHeat > p.heat.minimumRemainingHeat;
    info.fireAllowed = info.heatAllowed && info.allowedShootCount > 0;
    for (size_t i = 0; i < 3; ++i)
        info.online[i] = m[i].hasReceived && uint32_t(nowMs - m[i].timestamp) < p.motorTimeoutMs;
    info.wheelRpm[0] = m[0].speedRpm * p.friction.leftDirection;
    info.wheelRpm[1] = m[1].speedRpm * p.friction.rightDirection;
    friction_->wheelSpeedDifferenceRpm = info.wheelRpm[0] - info.wheelRpm[1];
    CSystemBoardLink::SRefereeEvent event;
    while (link_->TakeRefereeEvent(event)) {
        const float speed = event.referee.bullet_speed;
        if (!std::isfinite(speed) || speed <= 0 || speed < p.adaptive.statistics_min_m_s || speed > p.adaptive.statistics_max_m_s) {
            ++info.invalidSpeedPackets; continue;
        }
        if (speedSeen_ && speed == previousSpeed_) { ++info.duplicateSpeedPackets; continue; }
        previousSpeed_ = speed; speedSeen_ = true;
        ++info.newSpeedSamples; ++info.shot.sequence;
        info.shot.actual_m_s = speed; info.shot.valid = true; info.shot.limit_valid = false;
        info.shot.received_ms = info.shot.sample_ms = event.receivedMs;
        // 队列消费途中也可被RX抢占；逐事件读取当前时刻，保留真实排队年龄。
        const uint32_t eventNow = HAL_GetTick();
        friction_->ObserveShot(info.shot, eventNow, info.enable && info.online[0] && info.online[1]);
        dial_->ObserveShot(info.shot, eventNow);
    }
    nowMs = HAL_GetTick();
    // 重复的弹速包不改变sample_ms；统计清零也不重置previousSpeed_，旧值不会重新入窗。
    friction_->Process(info.enable, info.online[0] && info.online[1], m[0].speedRpm, m[1].speedRpm,
                       m[0].current, m[1].current, info.shot, nowMs);
    const uint32_t edge = commands.triggerEdges;
    // 无队列：同一周期多个命令沿最多接受一次，其余不会留到下周期补发。
    dial_->ObserveShot(info.shot, nowMs);
    dial_->Process(info.enable, info.commandValid, info.online[2], friction_->ready,
                   info.fireAllowed, info.feedMode, edge, m[2].totalEncoder, m[2].speedRpm, m[2].current, nowMs);
    int16_t left = friction_->currentLeft, right = friction_->currentRight, dial = dial_->currentDial;
    if (!info.enable) left = right = 0;
    if ((!info.enable && !dial_->calibrationOutput) || !info.commandValid || !info.online[2]) dial = 0;
    if (!info.online[0] || !info.online[1]) left = right = 0;
    SubmitCurrents(left, right, dial);
    const bool jam = dial_->dialState == EDialState::JAM_RELEASED || dial_->dialState == EDialState::CALIBRATION_FAILED ||
        dial_->dialState == EDialState::FAULT || friction_->frictionState == EFrictionState::FAULT;
    info.ready = info.enable && info.online[0] && info.online[1] && info.online[2] && friction_->ready &&
        info.fireAllowed && !jam && dial_->dialState == EDialState::READY && info.lastTxStatus == APP_OK;
    SLauncherFeedbackPack feedback{};
    feedback.fric1_heartbeat = info.online[0]; feedback.fric2_heartbeat = info.online[1]; feedback.feed_heartbeat = info.online[2];
    feedback.ready_to_fire = info.ready;
    feedback.fault_code = !info.online[0] || !info.online[1] || !info.online[2] || !info.commandValid || info.lastTxStatus != APP_OK ? 2 : jam ? 1 : 0;
    // 沿用规范的2位状态：00锁定、01开启、10异常、11保留；不借用保留值表示动作。
    feedback.launcher_state = jam || feedback.fault_code == 2 ? 2 : info.enable ? 1 : 0;
    link_->SetLauncherFeedback(feedback);
    ++info.taskCycles; info.lastUpdateMs = nowMs;
}
} // namespace my_engineer
