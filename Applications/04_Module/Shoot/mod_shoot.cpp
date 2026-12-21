/**
 * @file mod_shoot.cpp
 * @brief 摩擦轮PID、差速、弹速自适应统计和拨盘直接双环PID位控。
 * @details 协议解析在Communication，命令/反馈协调在System，本文件只计算机构状态与电流。
 */
#include "Shoot/mod_shoot.hpp"
#include <cstdlib>
namespace my_engineer {
namespace {
/**
 * @brief 限制摩擦轮控制量的绝对幅值。
 * @details v与limit单位相同，转交统一对称限幅函数；用于叠加差速补偿后的电流约束。
 * @return 限幅后的控制量。
 */
float Clamp(float v, float limit) { return Limit(v, limit); }
/**
 * @brief 判断布尔条件是否已连续成立指定时长。
 * @details 条件消失时清计时标志，首次成立记录since；now与duration单位ms，支持uint32回绕。
 * @return 条件连续成立时间达到duration时返回true。
 */
bool Confirmed(bool condition, bool &timing, uint32_t &since, uint32_t now, uint32_t duration) {
    if (!condition) { timing = false; return false; }
    if (!timing) { timing = true; since = now; }
    return uint32_t(now - since) >= duration;
}
}
/**
 * @brief 撤销双摩擦轮电流并复位运行控制状态。
 * @details 进入STOPPED，清PID、就绪计时、堵转计时和本次解堵次数；保留弹速统计及已学习转速供后续观察。
 */
void CModFriction::Stop() {
    differenceIntervalActive_ = false;
    frictionState = EFrictionState::STOPPED;
    currentLeft = currentRight = 0;
    ready = stable_ = leftBlocking_ = rightBlocking_ = false;
    frictionAttempts = 0;blockConfirmed_[0]=blockConfirmed_[1]=false;
    speed.learning = false;
    ResetFrictionPid();
}

/**
 * @brief 更新相邻新测速事件之间的轮速差峰值。
 * @details 仅在允许采样且差值有效时累计；比较绝对幅值并保留原正负号，连续两个新事件之间的完整窗口才发布有效峰值。
 */
void CModFriction::UpdateShotDifference(const ShootSpeedFeedback &shot, bool sampling) {
    if (!shot.valid) {
        differenceShotSeen_ = differenceIntervalActive_ = false;
        return;
    }
    if (!sampling || !std::isfinite(wheelSpeedDifferenceRpm)) {
        differenceShotSequence_ = shot.sequence; // 消费停轮期间的旧事件，开轮后等新发射再开始。
        differenceShotSeen_ = true;
        differenceIntervalActive_ = false;
        return;
    }
    if (!differenceShotSeen_ || shot.sequence != differenceShotSequence_) {
        const auto advance = static_cast<uint16_t>(shot.sequence - differenceShotSequence_);
        if (differenceIntervalActive_ && advance == 1) {
            shotIntervalPeakDifferenceRpm = std::fabs(wheelSpeedDifferenceRpm) > std::fabs(intervalPeakDifferenceRpm_) ?
                wheelSpeedDifferenceRpm : intervalPeakDifferenceRpm_;
            shotIntervalDifferenceValid = true;
        }
        // 绝对值仅用于比较，保存带符号原值；相同幅值保留先出现的样本。
        intervalPeakDifferenceRpm_ = wheelSpeedDifferenceRpm;
        differenceIntervalActive_ = differenceShotSeen_ = true;
        differenceShotSequence_ = shot.sequence;
    } else if (differenceIntervalActive_) {
        if (std::fabs(wheelSpeedDifferenceRpm) > std::fabs(intervalPeakDifferenceRpm_))
            intervalPeakDifferenceRpm_ = wheelSpeedDifferenceRpm;
    }
}
/**
 * @brief 执行一个摩擦轮控制周期。
 * @details 读取配置与原始rpm/电流，更新统计、使能及在线保护，推进起转/闭环/解堵状态并计算双轮电流；now使用HAL毫秒时基。
 * @param enabled 上层综合保护后的模块使能许可，false时撤销输出并复位运行态。
 * @param feedbackOnline 左右摩擦轮反馈同时新鲜的许可。
 * @param leftRpm 左摩擦轮原始反馈转子转速，rpm，尚未应用机械方向。
 * @param rightRpm 右摩擦轮原始反馈转子转速，rpm，尚未应用机械方向。
 * @param leftCurrent 左摩擦轮反馈电流，3508原始码。
 * @param rightCurrent 右摩擦轮反馈电流，3508原始码。
 * @param shot 最近一次有效裁判测速事件；本板根据主板USART10弹速变化生成的本地事件。
 * @param now 本周期单调时刻，HAL毫秒节拍，允许uint32回绕。
 */
void CModFriction::Process(bool enabled, bool feedbackOnline, float leftRpm, float rightRpm,
                          int leftCurrent, int rightCurrent, const ShootSpeedFeedback &shot, uint32_t now) {
    if (clearShotHistoryRequest == 1) {
        ShootSpeed_ClearHistory(&speed, &shot);
        shotIntervalPeakDifferenceRpm = 0;
        shotIntervalDifferenceValid = differenceIntervalActive_ = differenceShotSeen_ = false;
        clearShotHistoryRequest = 0;
    }
    param_ = ReadTuning(shootConfig);
    ObserveShot(shot, now, enabled && feedbackOnline);
    wheelSpeedDifferenceRpm = leftRpm * param_.friction.leftDirection - rightRpm * param_.friction.rightDirection;
    UpdateShotDifference(shot, enabled && feedbackOnline && frictionState != EFrictionState::FAULT);
    ready = false;
    if (!enabled) { Stop(); stopReason = EShootStopReason::DISABLED; return; }
    if (!ValidFrictionParam(param_)) {
        Stop(); frictionState = EFrictionState::FAULT;
        stopReason = EShootStopReason::PARAMETER_ERROR;
        return;
    }
    if (!feedbackOnline) {
        // 总使能仍保留为上层命令；掉线只撤销本周期输出，不锁死下一次在线恢复。
        Stop();
        stopReason = EShootStopReason::MOTOR_OFFLINE;
        return;
    }
    SyncPid(leftPid, param_.friction.leftPid, param_.friction.currentLimit);
    SyncPid(rightPid, param_.friction.rightPid, param_.friction.currentLimit);
    SyncPid(differencePid, param_.friction.differencePid, param_.friction.currentLimit);
    switch (frictionState) {
    case EFrictionState::STOPPED:
        frictionState = EFrictionState::SPINUP;
        frictionStart_ = stateMs_ = now;
        differenceFiltered_ = 0;
        break;
    case EFrictionState::FAULT:
        // 配置或反馈恢复后，只要有效开轮命令仍在，重新起转，无需关闭再开启总使能。
        frictionState = EFrictionState::SPINUP;
        frictionStart_ = stateMs_ = now;
        ResetFrictionPid();
        break;
    default: break;
    }
    const bool learn = frictionState == EFrictionState::NORMAL && stable_; // 仅摩擦轮正常且已开始就绪稳定计时时允许弹速自适应学习。
    ShootSpeed_Update(&speed, &param_.adaptive, param_.friction.baseRpm,
                      param_.friction.driverMaxRpm, &shot, learn, now);
    ready = UpdateFriction(now, leftRpm, rightRpm, leftCurrent, rightCurrent);
    stopReason = EShootStopReason::NONE;
    switch (frictionState) {
    case EFrictionState::FAULT:
        currentLeft = currentRight = 0;
        stopReason = EShootStopReason::FRICTION_STUCK;
        differenceIntervalActive_ = false;
        break;
    default: break;
    }
}

/**
 * @brief 清空左右速度环和差速环的历史状态。
 * @details 动作启停或解堵切换时调用，清除积分与误差，保留各环已同步的增益及限幅。
 */
void CModFriction::ResetFrictionPid() {
    PID_Reset(&leftPid);
    PID_Reset(&rightPid);
    PID_Reset(&differencePid);
}

/**
 * @brief 检测双摩擦轮是否持续低速且大电流。
 * @details left/right为方向归一化rpm，电流采用反馈原始码；任一侧连续达到门槛就启动解堵脉冲，脉冲次数耗尽后继续限流速度闭环。
 * @param now 本周期单调时刻，HAL毫秒节拍，允许uint32回绕。
 * @param left 按左轮方向修正后的供弹方向转子转速，rpm。
 * @param right 按右轮方向修正后的供弹方向转子转速，rpm。
 * @param leftCurrent 左摩擦轮反馈电流，3508原始码。
 * @param rightCurrent 右摩擦轮反馈电流，3508原始码。
 */
void CModFriction::CheckFrictionBlock(uint32_t now, float left, float right, int leftCurrent, int rightCurrent) {
    const auto &param = param_.friction; // 当前函数使用的初始化参数或本周期配置快照。
    const bool leftBlocked = std::fabs(left) < param.blockSpeedRpm && std::abs(leftCurrent) >= param.blockCurrent; // 左摩擦轮低速且大电流的瞬时堵转判据。
    const bool rightBlocked = std::fabs(right) < param.blockSpeedRpm && std::abs(rightCurrent) >= param.blockCurrent; // 右摩擦轮低速且大电流的瞬时堵转判据。
    const bool leftConfirmed = Confirmed(leftBlocked, leftBlocking_, blockLeftMs_, now, param.blockConfirmMs); // 左摩擦轮堵转判据是否持续达到确认时长。
    const bool rightConfirmed = Confirmed(rightBlocked, rightBlocking_, blockRightMs_, now, param.blockConfirmMs); // 右摩擦轮堵转判据是否持续达到确认时长。
    if(!leftBlocked)blockConfirmed_[0]=false;
    if(!rightBlocked)blockConfirmed_[1]=false;
    if(leftConfirmed&&!blockConfirmed_[0]){++blockCount[0];blockConfirmed_[0]=true;}
    if(rightConfirmed&&!blockConfirmed_[1]){++blockCount[1];blockConfirmed_[1]=true;}
    if (!leftConfirmed && !rightConfirmed) return;

    leftBlocking_ = rightBlocking_ = stable_ = false;
    if (frictionAttempts >= param.maxAttempts) {
        // 脉冲次数耗尽后继续限流速度闭环；保持开轮请求，不以未就绪或拨盘故障锁停摩擦轮。
        frictionState = EFrictionState::NORMAL;
        return;
    }
    ++frictionAttempts;
    frictionState = EFrictionState::BOOST;
    stateMs_ = now;
}

/**
 * @brief 推进摩擦轮运行状态并执行当前状态的控制。
 * @details 处理起转宽限、正常闭环、解堵脉冲和恢复等待；脉冲按方向输出限流电流，其余正常阶段调用速度闭环。
 * @param now 本周期单调时刻，HAL毫秒节拍，允许uint32回绕。
 * @param leftRpm 左摩擦轮原始反馈转子转速，rpm，尚未应用机械方向。
 * @param rightRpm 右摩擦轮原始反馈转子转速，rpm，尚未应用机械方向。
 * @param leftCurrent 左摩擦轮反馈电流，3508原始码。
 * @param rightCurrent 右摩擦轮反馈电流，3508原始码。
 * @return 双轮处于NORMAL且满足速度稳定条件时返回true。
 */
bool CModFriction::UpdateFriction(uint32_t now, float leftRpm, float rightRpm, int leftCurrent, int rightCurrent) {
    const auto &param = param_.friction; // 当前函数使用的初始化参数或本周期配置快照。
    const float left = leftRpm * param.leftDirection; // 按左轮方向修正后的供弹方向转子转速，rpm。
    const float right = rightRpm * param.rightDirection; // 按右轮方向修正后的供弹方向转子转速，rpm。

    switch (frictionState) {
    case EFrictionState::SPINUP:
        if (now - frictionStart_ >= param.startupGraceMs) frictionState = EFrictionState::NORMAL;
        break;
    case EFrictionState::NORMAL:
        break;
    case EFrictionState::BOOST:
        if (now - stateMs_ >= param.boostMs) {
            frictionState = EFrictionState::RECOVERY;
            stateMs_ = now;
            ResetFrictionPid();
        }
        break;
    case EFrictionState::RECOVERY:
        if (now - stateMs_ >= param.recoveryMs) {
            frictionState = EFrictionState::NORMAL;
            stateMs_ = now;
        }
        break;
    case EFrictionState::STOPPED:
    case EFrictionState::FAULT:
    default:
        frictionState = EFrictionState::FAULT;
        return false;
    }

    if (frictionState == EFrictionState::NORMAL) CheckFrictionBlock(now, left, right, leftCurrent, rightCurrent);
    switch (frictionState) {
    case EFrictionState::BOOST:
        currentLeft = Limit(param.boostCurrent, param.currentLimit) * param.leftDirection;
        currentRight = Limit(param.boostCurrent, param.currentLimit) * param.rightDirection;
        stable_ = false;
        return false;
    case EFrictionState::FAULT:
        return false;
    default:
        ApplyFrictionSpeed(left, right);
        return FrictionReady(now, left, right);
    }
}

/**
 * @brief 计算左右摩擦轮速度闭环与差速补偿电流。
 * @details left/right为出弹方向归一化rpm；先滤波左减右差值，满足补偿门槛后左加右减，再限流并映射回电机方向。
 * @param left 按左轮方向修正后的供弹方向转子转速，rpm。
 * @param right 按右轮方向修正后的供弹方向转子转速，rpm。
 */
void CModFriction::ApplyFrictionSpeed(float left, float right) {
    const auto &param = param_.friction; // 当前函数使用的初始化参数或本周期配置快照。
    const float target = speed.target_speed_rpm; // 弹速自适应给出的摩擦轮目标转子转速幅值，rpm。
    const float alpha = ShootControlDt / (param.differenceFilterTimeS + ShootControlDt); // 差速一阶低通系数，由控制周期和滤波时间常数计算。
    differenceFiltered_ += alpha * ((left - right) - differenceFiltered_);

    const bool wheelsFast = left > param.differenceMinRpm && right > param.differenceMinRpm; // 两摩擦轮是否都超过允许差速补偿的最低rpm。
    const bool correctDifference = param.differenceEnabled && wheelsFast; // 差速校正开关开启且两轮已达到补偿转速门槛。
    const float correction = correctDifference ? PID_Calc(&differencePid, 0, differenceFiltered_) : 0; // 差速环电流补偿量；左轮加、右轮减，原始电流码。
    const float leftCurrent = PID_Calc(&leftPid, target, left) + correction; ///< 左轮速度PID输出加上差速补偿后的电流原始码。
    const float rightCurrent = PID_Calc(&rightPid, target, right) - correction; ///< 右轮速度PID输出减去差速补偿后的电流原始码。
    currentLeft = static_cast<int16_t>(Clamp(leftCurrent, param.currentLimit) * param.leftDirection);
    currentRight = static_cast<int16_t>(Clamp(rightCurrent, param.currentLimit) * param.rightDirection);
}

/**
 * @brief 检查双轮是否已在目标速度附近持续稳定。
 * @details 左右转速均在误差带且状态为NORMAL时开始计时，任一条件失效即重置；now单位ms。
 * @param now 本周期单调时刻，HAL毫秒节拍，允许uint32回绕。
 * @param left 按左轮方向修正后的供弹方向转子转速，rpm。
 * @param right 按右轮方向修正后的供弹方向转子转速，rpm。
 * @return 连续稳定达到readyStableMs时返回true。
 */
bool CModFriction::FrictionReady(uint32_t now, float left, float right) {
    const auto &param = param_.friction; // 当前函数使用的初始化参数或本周期配置快照。
    const bool leftReady = std::fabs(left - speed.target_speed_rpm) <= param.readyErrorRpm; // 左摩擦轮速度是否位于就绪误差带内。
    const bool rightReady = std::fabs(right - speed.target_speed_rpm) <= param.readyErrorRpm; // 右摩擦轮速度是否位于就绪误差带内。
    const bool normal = frictionState == EFrictionState::NORMAL; // 摩擦轮当前是否为正常闭环状态。
    if (!leftReady || !rightReady || !normal) {
        stable_ = false;
        stableMs_ = now;
        return false;
    }
    if (!stable_) {
        stable_ = true;
        stableMs_ = now;
    }
    return now - stableMs_ >= param.readyStableMs;
}

// 每一个串口新弹速事件都经过此入口；即使同一DMA批次有多个变化也不丢统计。
/**
 * @brief 消费一个测速事件并更新弹速统计与轮速差窗口。
 * @details 同一测速序号不重复入窗；allowLearning还需同时满足摩擦轮正常且稳定才允许学习，关闭学习仍保留统计。
 * @param shot 本板识别的弹速变化事件，含唯一序号、弹速m/s及本板接收时刻。
 * @param now 消费事件时的HAL毫秒时刻，用于检查真实排队年龄。
 * @param allowLearning 当前开轮和反馈在线的上层许可；false只更新统计，不学习目标转速。
 */
void CModFriction::ObserveShot(const ShootSpeedFeedback &shot, uint32_t now, bool allowLearning) {
    const auto p = ReadTuning(shootConfig);
    ShootSpeed_Update(&speed, &p.adaptive, p.friction.baseRpm, p.friction.driverMaxRpm,
                      &shot, allowLearning && frictionState == EFrictionState::NORMAL && stable_, now);
    UpdateShotDifference(shot, frictionState != EFrictionState::STOPPED && frictionState != EFrictionState::FAULT);
}
/**
 * @brief 清空拨盘位置环和速度环的历史状态。
 * @details 在动作切换、停止或卸力时调用；不改变PID增益、输出限幅和校准零点。
 */
void CModDial::ResetDialPid() {
    PID_Reset(&dialPositionPid);
    PID_Reset(&dialSpeedPid);
}

/**
 * @brief 清除拨盘转速目标及连续到位计时。
 * @details 在动作切换、暂停或卸力时调用；不改目标位置、PID增益和机械校准零点。
 */
void CModDial::ResetMoveState() {
    dialSpeedTargetRpm = 0;
    arrivedTiming_ = false;
}

/**
 * @brief 校准寻基准时直接执行速度闭环。
 * @param targetRpm 转子目标转速rpm，正负沿电机反馈方向。
 * @param rpm 电机实际反馈转速rpm。
 * @return 经速度PID限幅后的电流原始码；最终还受拨盘总电流限制。
 */
int16_t CModDial::SpeedControl(float targetRpm, float rpm) {
    dialSpeedTargetRpm = Limit(targetRpm, param_.dial.speedLimitRpm);
    return static_cast<int16_t>(PID_Calc(&dialSpeedPid, dialSpeedTargetRpm, rpm));
}

/**
 * @brief 直接以最终目标位置执行位置外环与速度内环，不生成中间轨迹或速度前馈。
 * @param target 最终目标累计转子编码器计数，保留double避免大累计计数丢失小角度误差。
 * @param position 电机实际累计转子编码器计数。
 * @param rpm 实际转子转速rpm。
 * @return 电流原始码；位置环输出和总速度限幅共同限制速度目标，速度环及总限流限制电流。
 */
int16_t CModDial::PositionControl(double target, int64_t position, float rpm) {
    const float errorDeg = static_cast<float>(target - static_cast<double>(position)) * 360.0f / 8192.0f;
    dialSpeedTargetRpm = Limit(PID_Calc(&dialPositionPid, errorDeg, 0), param_.dial.speedLimitRpm);
    return static_cast<int16_t>(PID_Calc(&dialSpeedPid, dialSpeedTargetRpm, rpm));
}

/**
 * @brief 用同一组双环PID保持指定位置，保留速度环和位置环的有效积分。
 * @param target 需要保持的累计转子编码器计数。
 * @param position 实际累计转子编码器计数。
 * @param rpm 实际转子转速rpm。
 * @return 保持电流原始码；调用方负责运行许可及保持堵转检测。
 */
int16_t CModDial::HoldControl(double target, int64_t position, float rpm) {
    ResetMoveState();
    return PositionControl(target, position, rpm);
}

/**
 * @brief 判断实际机械位置与速度是否已连续稳定到位，不依赖任何轨迹完成标志。
 * @param position 实际累计转子编码器计数。
 * @param rpm 实际转子转速rpm。
 * @param now HAL毫秒时刻，允许uint32自然回绕。
 * @param tolerance 目标位置允许误差，单位为转子计数，由配置的输出轴角度换算。
 * @return 位置误差和速度同时满足配置门槛并持续arrivedStableMs时返回true。
 */
bool CModDial::MoveArrived(int64_t position, float rpm, uint32_t now, double tolerance) {
    const auto &p = param_.dial;
    const bool arrived = std::fabs(dialTarget - static_cast<double>(position)) <= tolerance &&
        std::fabs(rpm) <= p.arrivedSpeedRpm;
    return Confirmed(arrived, arrivedTiming_, arrivedMs_, now, p.arrivedStableMs);
}

/**
 * @brief 检查发射运动是否堵转或长时间无进展。
 * @details 低速大电流连续达到阈值，或实际位置未达到最小有效位移而超过进展时限，任一成立即判定堵转。
 * @return 需要进入堵转卸力时返回true；本函数不直接改变状态。
 */
bool CModDial::MoveBlocked(uint32_t now, int64_t position, float rpm, int current) {
    const auto &param = param_.dial;
    const bool slowAndLoaded = std::fabs(rpm) < param.blockSpeedRpm && std::abs(current) > param.blockCurrent;
    if (Confirmed(slowAndLoaded, dialBlocking_, dialBlockMs_, now, param.blockConfirmMs)) return true;
    const double progressStep = std::max(DialDegToCounts(param.progressMinDeg),
                                         DialDegToCounts(param.singleAdvanceDeg) * param.progressFraction);
    if (std::llabs(position - progressPosition_) >= progressStep) {
        progressPosition_ = position;
        progressMs_ = now;
    }
    return ElapsedMsSince(now, progressMs_) >= param.moveTimeoutMs;
}

/**
 * @brief 将一个命令至测速反馈的延迟加入统计窗口。
 * @details delayMs单位ms，环形保留最近100项并计算均值、总体方差、最小/最大值和极差。
 */
void CModDial::UpdateDelayStatistics(SShotDelayStatistics &statistics, uint32_t delayMs) {
    statistics.samplesMs[statistics.next] = delayMs;
    statistics.next = static_cast<uint16_t>((statistics.next + 1U) % statistics.samplesMs.size());
    if (statistics.count < statistics.samplesMs.size()) ++statistics.count;
    double sum = 0;
    statistics.minMs = statistics.samplesMs[0];
    statistics.maxMs = statistics.samplesMs[0];
    for (uint16_t i = 0; i < statistics.count; ++i) {
        const uint32_t sample = statistics.samplesMs[i];
        sum += sample;
        statistics.minMs = std::min(statistics.minMs, sample);
        statistics.maxMs = std::max(statistics.maxMs, sample);
    }
    statistics.meanMs = static_cast<float>(sum / statistics.count);
    double squaredError = 0;
    for (uint16_t i = 0; i < statistics.count; ++i) {
        const double error = statistics.samplesMs[i] - statistics.meanMs;
        squaredError += error * error;
    }
    statistics.varianceMs2 = static_cast<float>(squaredError / statistics.count);
    statistics.rangeMs = statistics.maxMs - statistics.minMs;
}


/**
 * @brief 清空单发测速延迟的统计和显示值。
 * @details 清样本窗口、均值方差、样本数和超时数；保留已经发出的待测速请求与当前机械动作。
 */
void CModDial::ClearDelayStatistics() {
    singleDelayStatistics = {};
    shotDelaySamples = shotDelayTimeouts = lastShotDelayMs = 0;
    shotDelayValid = false;
    // 已发出的请求仍等待自己的测速，不撤销当前动作。
}
/**
 * @brief 登记一次已接受单发的起始时刻。
 * @details now为本板接受命令时的毫秒时刻；固定环形队列满时丢弃最旧项并计超时，不分配堆内存。
 */
void CModDial::QueueLatency(uint32_t now) {
    if (latencyCount_ == LatencyCapacity) {
        latencyHead_ = (latencyHead_ + 1) % LatencyCapacity;
        --latencyCount_; ++shotDelayTimeouts;
    }
    latency_[latencyTail_] = {now};
    latencyTail_ = (latencyTail_ + 1) % LatencyCapacity;
    ++latencyCount_; shotDelayWaiting = true;
}
/**
 * @brief 用新测速事件匹配待处理的单发延迟。
 * @details 先移除已超时请求，再将新序号的测速与最早未匹配命令对应；早于命令的测速不匹配，延迟包含主板转发和串口传输时间。
 * @param shot 最近一次新弹速事件；相同序号不会重复匹配延迟。
 * @param now 当前HAL毫秒时刻，用于清除等待测速已超时的请求。
 */
void CModDial::ObserveShot(const ShootSpeedFeedback &shot, uint32_t now) {
    const auto p = ReadTuning(shootConfig);
    while (latencyCount_ && uint32_t(now - latency_[latencyHead_].startMs) >= p.dial.shotFeedbackTimeoutMs) {
        latencyHead_ = (latencyHead_ + 1) % LatencyCapacity;
        --latencyCount_; ++shotDelayTimeouts;
    }
    const bool fresh = shot.valid && (!shotSequenceInitialized_ || shot.sequence != shotSequenceSeen_);
    if (fresh) {
        shotSequenceSeen_ = shot.sequence; shotSequenceInitialized_ = true;
        if (latencyCount_) {
            const uint32_t delay = shot.received_ms - latency_[latencyHead_].startMs;
            // 先于命令到达的测速不能错误匹配；保留请求等待后续事件。
            if (delay < 0x80000000U) {
                latencyHead_ = (latencyHead_ + 1) % LatencyCapacity; --latencyCount_;
                lastShotDelayMs = delay; ++shotDelaySamples; shotDelayValid = true;
                UpdateDelayStatistics(singleDelayStatistics, delay);
            }
        }
    }
    shotDelayWaiting = latencyCount_ != 0;
}
/**
 * @brief 停止当前拨盘动作并以实际位置更新目标。
 * @details position为累计转子计数；清控制状态和PID、零电流，撤销校准/保持输出许可，并清堵转连续计时。
 */
void CModDial::StopAt(int64_t position) {
    ResetMoveState(); ResetDialPid();
    currentDial = 0; dialTarget = position;
    dialAngleDeg = targetAngleDeg = DialCountsToDeg(static_cast<double>(position - dialOrigin));
    errorAngleDeg = 0; // 停止时仍发布实际位置，避免失能早退留下旧观察角度。
    holdOutput = calibrationOutput = false;
    dialBlocking_ = holdBlocking_ = false;
}
/**
 * @brief 进入拨盘堵转锁存并立即卸力。
 * @details 清控制状态、PID和待测速队列，将电流置0并取消保持；异常持续配置时长后等待新沿，不自动续发。
 */
void CModDial::ReleaseJam(uint32_t now) {
    // 任何进入堵转的分支都集中在此卸力，禁止后续HoldControl覆盖零电流。
    ResetMoveState(); ResetDialPid(); currentDial = 0;
    holdOutput = calibrationOutput = false;
    dialBlocking_ = holdBlocking_ = false;
    dialState = EDialState::JAM_RELEASED;
    stopReason = EShootStopReason::DIAL_STUCK;
    stateMs_=now;awaitingNewTrigger=true;recoveryElapsedMs=0;
    latencyHead_ = latencyTail_ = latencyCount_ = 0;
    shotDelayWaiting = false;
}
/** @brief 撤销本次校准和运动；枪头拆卸、主板掉线或会话变化后不能沿用旧弹位。 */
void CModDial::InvalidateCalibration(int64_t position) {
    if(dialState==EDialState::CALIBRATION_SEEK||dialState==EDialState::CALIBRATION_BACKOFF)++calibrationFailureCount;
    StopAt(position);calibrated=false;dialState=EDialState::UNCALIBRATED;
    retryUsed=false;awaitingNewTrigger=false;calibrationRequest=0;
    latencyHead_=latencyTail_=latencyCount_=0;shotDelayWaiting=false;
}
/** @brief 消费总使能关闭边沿，取消旧发射/重试；下一次使能也不得续跑旧目标。 */
void CModDial::CancelMotion(int64_t position) {
    if(dialState==EDialState::CALIBRATION_SEEK||dialState==EDialState::CALIBRATION_BACKOFF)FailCalibration(position);
    else {StopAt(position);if(dialState!=EDialState::CALIBRATION_FAILED&&dialState!=EDialState::FAULT&&dialState!=EDialState::JAM_RELEASED)dialState=calibrated?EDialState::READY:EDialState::UNCALIBRATED;}
    awaitingNewTrigger=true;retryUsed=false;latencyHead_=latencyTail_=latencyCount_=0;shotDelayWaiting=false;
}
/** @brief 校准失败只计进入事件并立即卸力；重新校准必须由System重新发起。 */
void CModDial::FailCalibration(int64_t position) {
    if(dialState!=EDialState::CALIBRATION_FAILED)++calibrationFailureCount;
    StopAt(position);calibrated=false;dialState=EDialState::CALIBRATION_FAILED;
}
/** @brief 首次堵转保存绝对目标并反向500转子rpm，计时从本周期首次下发目标起开始。 */
void CModDial::BeginRecovery(float rpm,uint32_t now) {
    ++jamCount;retryUsed=true;retryTarget_=dialTarget;ResetMoveState();ResetDialPid();
    dialBlocking_=holdBlocking_=false;dialState=EDialState::JAM_REVERSE;stateMs_=now;
    currentDial=SpeedControl(-param_.dial.direction*param_.dial.jamReverseMotorRpm,rpm);
    recoveryElapsedMs=0;
}
/**
 * @brief 每1ms推进拨盘校准、单发、一次反转重试和异常卸力；不发送CAN。
 * @details enabled/commandValid/feedbackOnline任何一项撤销都立即零电流；总使能不能被校准或解堵绕过。
 *          新请求只在空闲且calibrated、轮速和裁判许可齐全时接纳，忙时消费不缓存。
 *          反转后继续原绝对目标；重试失败卸力500ms，随后仍零电流等待新沿。
 * @param enabled 主板有效总使能，false禁止所有运动。
 * @param commandValid 主板及0x00有效期许可，false不能续跑旧动作。
 * @param feedbackOnline 拨盘真实CAN反馈有效许可。
 * @param frictionReady 双摩擦轮稳定就绪，仅接纳新发和向前供弹需要。
 * @param fireAllowed 新鲜主板热量/允许发数许可，只约束新发，不重复扣热。
 * @param feedMode false中止供弹，不能启动或继续解堵。
 * @param sequence 已累计触发上升沿计数，本周期无条件消费，不排队。
 * @param position 累计转子编码器计数；rpm为转子rpm，current为反馈电流码，now为HAL ms。
 */
void CModDial::Process(bool enabled,bool commandValid,bool feedbackOnline,bool frictionReady,
                      bool fireAllowed,bool feedMode,uint32_t sequence,int64_t position,float rpm,int current,uint32_t now) {
    param_=ReadTuning(shootConfig);const auto &p=param_.dial;measuredSpeedRpm=rpm;
    const bool request=sequence!=singleSeen_;singleSeen_=sequence;
    holdOutput=calibrationOutput=false;
    if(clearDelayStatisticsRequest==1){ClearDelayStatistics();clearDelayStatisticsRequest=0;}
    const bool calibrate=calibrationRequest==1;calibrationRequest=0;
    if(!ValidDialParam(param_)){StopAt(position);calibrated=false;dialState=EDialState::FAULT;stopReason=EShootStopReason::PARAMETER_ERROR;return;}
    SyncPid(dialPositionPid,p.positionPid,p.speedLimitRpm);SyncPid(dialSpeedPid,p.speedPid,p.currentLimit);
    if(!initialized_){dialOrigin=position;dialTarget=position;initialized_=true;}
    if(!feedbackOnline||!commandValid) {
        if(dialState==EDialState::CALIBRATION_SEEK||dialState==EDialState::CALIBRATION_BACKOFF)FailCalibration(position);
        else {StopAt(position);dialState=EDialState::UNCALIBRATED;calibrated=false;}
        stopReason=!commandValid?EShootStopReason::LINK_LOST:EShootStopReason::MOTOR_OFFLINE;return;
    }
    if(!enabled) {
        if(dialState==EDialState::CALIBRATION_SEEK||dialState==EDialState::CALIBRATION_BACKOFF)FailCalibration(position);
        else {const auto state=dialState;StopAt(position);if(state!=EDialState::CALIBRATION_FAILED&&state!=EDialState::FAULT&&state!=EDialState::JAM_RELEASED)dialState=calibrated?EDialState::READY:EDialState::UNCALIBRATED;}
        stopReason=EShootStopReason::DISABLED;return;
    }
    if(calibrate){StopAt(position);calibrated=false;awaitingNewTrigger=false;retryUsed=false;dialState=EDialState::CALIBRATION_SEEK;stateMs_=now;}
    const bool calibrating=dialState==EDialState::CALIBRATION_SEEK||dialState==EDialState::CALIBRATION_BACKOFF;
    if(calibrating) {
        calibrationOutput=true;
        switch(dialState) {
        case EDialState::CALIBRATION_SEEK:
            currentDial=SpeedControl(p.direction*p.calibrationSpeedRpm,rpm);
            if(Confirmed(std::abs(current)>=p.calibrationStallCurrent&&std::fabs(rpm)<=p.calibrationStallSpeedRpm,
                         dialBlocking_,dialBlockMs_,now,p.calibrationStallConfirmMs)) {
                dialTarget=double(position)-p.direction*DialDegToCounts(p.calibrationBackoffDeg);
                ResetMoveState();ResetDialPid();currentDial=0;dialBlocking_=false;
                dialState=EDialState::CALIBRATION_BACKOFF;stateMs_=now;
            } else if(uint32_t(now-stateMs_)>=p.calibrationSeekTimeoutMs)FailCalibration(position);
            break;
        case EDialState::CALIBRATION_BACKOFF:
            currentDial=PositionControl(dialTarget,position,rpm);
            if(MoveArrived(position,rpm,now,DialDegToCounts(p.calibrationArrivedDeg))) {
                dialOrigin=position;StopAt(position);calibrated=true;dialState=EDialState::READY;
            } else if(uint32_t(now-stateMs_)>=p.calibrationBackoffTimeoutMs)FailCalibration(position);
            break;
        default:break;
        }
    } else if(dialState==EDialState::CALIBRATION_FAILED||dialState==EDialState::FAULT||!calibrated) {
        currentDial=0;
    } else if(dialState==EDialState::JAM_RELEASED) {
        currentDial=0;recoveryElapsedMs=now-stateMs_;
        if(recoveryElapsedMs>=p.jamReleasedMs) {
            // 本周期只解除异常，消费掉此周期请求；后续必须新沿，且不跳回失败前目标。
            StopAt(position);dialState=EDialState::READY;awaitingNewTrigger=true;retryUsed=false;
        }
    } else if(!feedMode) {
        const bool recovering=dialState==EDialState::JAM_REVERSE||dialState==EDialState::RETRY_WAIT||dialState==EDialState::RETRY_FORWARD;
        if(recovering){ReleaseJam(now);}
        else {
            if(dialState!=EDialState::READY)StopAt(position);
            dialState=EDialState::READY;
            if(!awaitingNewTrigger) {
                currentDial=HoldControl(dialTarget,position,rpm);holdOutput=true;
                if(Confirmed(std::fabs(DialCountsToDeg(dialTarget-position))>p.holdBlockDeg&&std::abs(current)>p.holdBlockCurrent,
                             holdBlocking_,holdBlockMs_,now,p.holdBlockMs)){++holdJamCount;ReleaseJam(now);}
            }
        }
    } else {
        if(request) {
            if(dialState==EDialState::READY&&frictionReady&&fireAllowed) {
                dialTarget=double(position)+p.direction*DialDegToCounts(p.singleAdvanceDeg);
                ResetMoveState();ResetDialPid();dialBlocking_=false;retryUsed=false;awaitingNewTrigger=false;
                dialState=EDialState::SHOT_FORWARD;stateMs_=progressMs_=now;progressPosition_=position;
                ++acceptedShots;QueueLatency(now);
            } else ++rejectedShots;
        }
        switch(dialState) {
        case EDialState::JAM_REVERSE:
            recoveryElapsedMs=now-stateMs_;
            if(recoveryElapsedMs<p.jamReverseDurationMs)currentDial=SpeedControl(-p.direction*p.jamReverseMotorRpm,rpm);
            else {StopAt(position);dialState=EDialState::RETRY_WAIT;stateMs_=now;}
            break;
        case EDialState::RETRY_WAIT:
            currentDial=0;
            if(frictionReady) {
                dialTarget=retryTarget_;ResetMoveState();ResetDialPid();dialBlocking_=false;
                progressPosition_=position;progressMs_=retryStartedMs_=now;dialState=EDialState::RETRY_FORWARD;
            } else if(uint32_t(now-stateMs_)>=p.retryFrictionWaitMs){++retryFailureCount;ReleaseJam(now);}
            break;
        case EDialState::RETRY_FORWARD:
            if(uint32_t(now-retryStartedMs_)>=p.retryForwardTimeoutMs){++retryFailureCount;ReleaseJam(now);break;}
            if(!frictionReady){currentDial=0;ResetDialPid();progressPosition_=position;progressMs_=now;arrivedTiming_=false;break;}
            currentDial=PositionControl(dialTarget,position,rpm);
            if(MoveArrived(position,rpm,now,DialDegToCounts(p.arrivedDeg))) {
                ++completedShots;++retrySuccessCount;dialState=EDialState::READY;ResetDialPid();currentDial=0;
            } else if(MoveBlocked(now,position,rpm,current)){++retryFailureCount;ReleaseJam(now);}
            break;
        case EDialState::SHOT_FORWARD:
            if(!frictionReady){savedTarget_=dialTarget;StopAt(position);dialState=EDialState::PAUSED;break;}
            currentDial=PositionControl(dialTarget,position,rpm);
            if(MoveArrived(position,rpm,now,DialDegToCounts(p.arrivedDeg))) {
                ++completedShots;dialState=EDialState::READY;ResetDialPid();currentDial=0;
            } else if(MoveBlocked(now,position,rpm,current))BeginRecovery(rpm,now);
            break;
        case EDialState::PAUSED:
            if(frictionReady) {
                dialTarget=savedTarget_;ResetMoveState();ResetDialPid();progressPosition_=position;progressMs_=now;
                dialBlocking_=false;dialState=EDialState::SHOT_FORWARD;
            } else {
                currentDial=HoldControl(dialTarget,position,rpm);holdOutput=true;
                if(Confirmed(std::fabs(DialCountsToDeg(dialTarget-position))>p.holdBlockDeg&&std::abs(current)>p.holdBlockCurrent,
                             holdBlocking_,holdBlockMs_,now,p.holdBlockMs)){++holdJamCount;ReleaseJam(now);}
            }
            break;
        case EDialState::READY:
            if(awaitingNewTrigger){currentDial=0;break;}
            currentDial=HoldControl(dialTarget,position,rpm);holdOutput=true;
            if(Confirmed(std::fabs(DialCountsToDeg(dialTarget-position))>p.holdBlockDeg&&std::abs(current)>p.holdBlockCurrent,
                         holdBlocking_,holdBlockMs_,now,p.holdBlockMs)){++holdJamCount;ReleaseJam(now);}
            break;
        default:currentDial=0;break;
        }
    }
    currentDial=int16_t(Limit(currentDial,p.currentLimit));
    if(dialState==EDialState::JAM_RELEASED||dialState==EDialState::CALIBRATION_FAILED||dialState==EDialState::FAULT) {
        currentDial=0;holdOutput=calibrationOutput=false;
        stopReason=dialState==EDialState::FAULT?EShootStopReason::PARAMETER_ERROR:EShootStopReason::DIAL_STUCK;
    } else stopReason=fireAllowed?EShootStopReason::NONE:EShootStopReason::REFEREE_DISABLED;
    dialAngleDeg=DialCountsToDeg(double(position-dialOrigin));targetAngleDeg=DialCountsToDeg(dialTarget-dialOrigin);errorAngleDeg=DialCountsToDeg(dialTarget-position);
}
} // namespace my_engineer
