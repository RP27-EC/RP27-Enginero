/** @file mod_shoot.hpp @brief 同一文件维护摩擦轮与拨盘；不直接依赖串口协议、任务或CAN发送。 */
#pragma once
#include "Shoot/conf_shoot.hpp"
#include "Shoot/algo_scurve.hpp"
namespace my_engineer {
enum class EFrictionState : uint8_t { STOPPED = 0, SPINUP, NORMAL, BOOST, RECOVERY, FAULT };
enum class EDialState : uint8_t { UNCALIBRATED = 0, CALIBRATION_SEEK, CALIBRATION_BACKOFF,
    READY, SHOT_FORWARD, PAUSED, JAM_RELEASED, CALIBRATION_FAILED, FAULT };
enum class EShootStopReason : uint8_t { NONE = 0, DISABLED, REMOTE_LOST, LINK_LOST, MOTOR_OFFLINE,
    CAN_FAULT, FRICTION_STUCK, DIAL_STUCK, TASK_TIMEOUT, PARAMETER_ERROR, REFEREE_DISABLED };
struct SShotDelayStatistics {
    std::array<uint32_t, 100> samplesMs{};
    float meanMs = 0, varianceMs2 = 0; ///< 命令到本板接收新弹速值的均值ms、总体方差ms²，含通信延迟。
    uint32_t minMs = 0, maxMs = 0, rangeMs = 0;
    uint16_t count = 0, next = 0;
};
class CModFriction {
public:
    EFrictionState frictionState = EFrictionState::STOPPED; ///< 摩擦轮状态：停0、起转1、正常2、解堵脉冲3、恢复4、故障5。
    EShootStopReason stopReason = EShootStopReason::DISABLED; ///< 发射停止原因，按EShootStopReason枚举区分未使能、失联、堵转等。
    float wheelSpeedDifferenceRpm = 0; ///< 方向修正后的左轮转速减右轮转速，rpm；每控制周期更新。
    float shotIntervalPeakDifferenceRpm = 0; ///< 最近完整相邻测速事件区间内绝对值最大的左减右差速，rpm，保留符号。
    bool shotIntervalDifferenceValid = false; ///< 已得到至少一个完整发射间隔峰值统计。
    ShootSpeedState speed {}; ///< 弹速自适应的运行状态，含目标rpm、弹速样本和统计窗口。
    volatile uint8_t clearShotHistoryRequest = 0; ///< MemRW3写1清除弹速历史，处理后自动回0。
    // leftPid：左摩擦轮速度环，转子rpm到3508电流原始码。
    // rightPid：右摩擦轮速度环，转子rpm到3508电流原始码。
    // differencePid：左右轮速度差补偿环，输出差动电流码。
    PID_Controller_t leftPid {}, rightPid {}, differencePid {};
    // currentLeft：左摩擦轮PID与差速补偿后的电流指令，3508原始码。
    // currentRight：右摩擦轮PID与差速补偿后的电流指令，3508原始码。
    int16_t currentLeft = 0, currentRight = 0;
    uint32_t frictionAttempts = 0; ///< 本次摩擦轮解堵已尝试的次数。
    bool ready = false; ///< 摩擦轮是否经过速度误差和稳定时长确认，可作为拨盘联锁许可。
    /**
     * @brief 初始化摩擦轮弹速运行对象。
     * @details 清零自适应和统计状态，在任务开始前调用；不启动任务、不发送CAN，也不使能电机。
     */
    void Init() { ShootSpeed_Init(&speed); }
    /**
     * @brief 消费一个测速事件并更新弹速统计与轮速差窗口。
     * @details 同一测速序号不重复入窗；allowLearning还需同时满足摩擦轮正常且稳定才允许学习，关闭学习仍保留统计。
     * @param shot 本板识别的弹速变化事件，含唯一序号、弹速m/s及本板接收时刻。
     * @param now 消费事件时的HAL毫秒时刻，用于检查真实排队年龄。
     * @param allowLearning 当前开轮和反馈在线的上层许可；false只更新统计，不学习目标转速。
     */
    void ObserveShot(const ShootSpeedFeedback &, uint32_t, bool allowLearning = false); ///< 逐事件统计；当前开轮和在线许可同时成立才允许学习。
    /**
     * @brief 执行一个摩擦轮控制周期。
     * @details 读取配置与原始rpm/电流，更新统计、使能及在线保护，推进起转/闭环/解堵状态并计算双轮电流；now使用HAL毫秒时基。
     * @param enabled 上层综合保护后的模块使能许可，false时撤销输出并复位运行态。
     * @param feedbackOnline 左右摩擦轮反馈同时新鲜的许可。
     * @param leftRpm 左摩擦轮原始反馈转子转速，rpm，尚未应用机械方向。
     * @param rightRpm 右摩擦轮原始反馈转子转速，rpm，尚未应用机械方向。
     * @param leftCurrent 左摩擦轮反馈电流原始码。
     * @param rightCurrent 右摩擦轮反馈电流原始码。
     * @param shot 最近一次有效裁判测速事件；本板根据主板USART10弹速变化生成的本地事件。
     * @param now 本周期单调时刻，HAL毫秒节拍，允许uint32回绕。
     */
    void Process(bool enabled, bool feedbackOnline, float leftRpm, float rightRpm,
                 int leftCurrent, int rightCurrent, const ShootSpeedFeedback &shot, uint32_t now);
private:
    SShootParam param_; ///< 本周期完整发射配置快照，防止控制中途读取到参数半更新。
    // frictionStart_：摩擦轮开始起转的时刻，ms，用于起转宽限。
    // stateMs_：当前起转/解堵/回追状态进入时刻，ms。
    // stableMs_：双轮速度进入就绪误差带的起始时刻，ms。
    uint32_t frictionStart_ = 0, stateMs_ = 0, stableMs_ = 0;
    // blockLeftMs_：左摩擦轮堵转判据开始持续成立的时刻，ms。
    // blockRightMs_：右摩擦轮堵转判据开始持续成立的时刻，ms。
    uint32_t blockLeftMs_ = 0, blockRightMs_ = 0;
    // stable_：双轮处于就绪误差带的持续计时是否已经开始。
    // leftBlocking_：左摩擦轮堵转持续计时标志。
    // rightBlocking_：右摩擦轮堵转持续计时标志。
    bool stable_ = false, leftBlocking_ = false, rightBlocking_ = false;
    float differenceFiltered_ = 0; ///< 左右轮按方向归一化后的转速差低通值，rpm。
    float intervalPeakDifferenceRpm_ = 0;
    uint16_t differenceShotSequence_ = 0;
    bool differenceShotSeen_ = false, differenceIntervalActive_ = false;
    /**
     * @brief 更新相邻新测速事件之间的轮速差峰值。
     * @details 仅在允许采样且差值有效时累计；比较绝对幅值并保留原正负号，连续两个新事件之间的完整窗口才发布有效峰值。
     */
    void UpdateShotDifference(const ShootSpeedFeedback &, bool);
public:
    /**
     * @brief 撤销双摩擦轮电流并复位运行控制状态。
     * @details 进入STOPPED，清PID、就绪计时、堵转计时和本次解堵次数；保留弹速统计及已学习转速供后续观察。
     */
    void Stop();
private:
    /**
     * @brief 清空左右速度环和差速环的历史状态。
     * @details 动作启停或解堵切换时调用，清除积分与误差，保留各环已同步的增益及限幅。
     */
    void ResetFrictionPid();
    /**
     * @brief 检测双摩擦轮是否持续低速且大电流。
     * @details left/right为方向归一化rpm，电流采用反馈原始码；任一侧连续达到门槛就启动解堵脉冲，次数耗尽则进入FAULT。
     */
    void CheckFrictionBlock(uint32_t, float, float, int, int);
    /**
     * @brief 推进摩擦轮运行状态并执行当前状态的控制。
     * @details 处理起转宽限、正常闭环、解堵脉冲和恢复等待；脉冲按方向输出限流电流，其余正常阶段调用速度闭环。
     * @return 双轮处于NORMAL且满足速度稳定条件时返回true。
     */
    bool UpdateFriction(uint32_t, float, float, int, int);
    /**
     * @brief 计算左右摩擦轮速度闭环与差速补偿电流。
     * @details left/right为出弹方向归一化rpm；先滤波左减右差值，满足补偿门槛后左加右减，再限流并映射回电机方向。
     */
    void ApplyFrictionSpeed(float, float);
    /**
     * @brief 检查双轮是否已在目标速度附近持续稳定。
     * @details 左右转速均在误差带且状态为NORMAL时开始计时，任一条件失效即重置；now单位ms。
     * @return 连续稳定达到readyStableMs时返回true。
     */
    bool FrictionReady(uint32_t, float, float);
};

/** 拨盘仅单发：正常堵转锁存后零电流，下一次有效发射上升沿从当前位置恢复。 */
class CModDial {
public:
    EDialState dialState = EDialState::UNCALIBRATED; ///< 未校准0/寻找1/回退2/就绪3/前进4/暂停5/堵转卸力6/校准失败7/参数故障8。
    EShootStopReason stopReason = EShootStopReason::DISABLED;
    PID_Controller_t dialPositionPid{}, dialSpeedPid{}; ///< 转子°→rpm位置环，rpm→电流码速度环。
    int16_t currentDial = 0; ///< 最终拨盘电流原始码；JAM_RELEASED始终为0。
    float dialSpeedTargetRpm = 0, plannedSpeedRpm = 0, plannedAccelerationRpmPerS = 0;
    float measuredSpeedRpm = 0, trajectoryDurationMs = 0;
    double plannedPositionCounts = 0, dialTarget = 0; ///< 内部规划转子计数，仅内部控制使用。
    int64_t dialOrigin = 0; ///< 校准回退完成后的转子累计计数零点。
    double dialAngleDeg = 0, targetAngleDeg = 0, plannedAngleDeg = 0, errorAngleDeg = 0; ///< 拨盘输出轴角度°。
    EScurvePhase trajectoryPhase = EScurvePhase::IDLE;
    bool trajectoryComplete = true, calibrated = false, calibrationOutput = false, holdOutput = false;
    uint32_t acceptedShots = 0, completedShots = 0, jamCount = 0, rejectedShots = 0;
    uint32_t lastShotDelayMs = 0, shotDelaySamples = 0, shotDelayTimeouts = 0;
    bool shotDelayValid = false, shotDelayWaiting = false;
    SShotDelayStatistics singleDelayStatistics{};
    volatile uint8_t calibrationRequest = 0; ///< 调试器写1请求机械校准，处理后回0；协议无校准位，不占用保留字节。
    volatile uint8_t clearDelayStatisticsRequest = 0; ///< 写1仅清延迟统计，不改变运动目标或校准零位。
    /**
     * @brief 执行一个拨盘校准、单发或保护周期。
     * @details 综合当前使能、命令有效性、CAN在线、摩擦轮就绪和裁判许可，消费新上升沿，推进S曲线及校准；堵转恢复从实际位置重新规划，统一限制最终电流。
     * @param enabled 主板当前有效总使能；false时普通发射零电流，显式校准使用独立许可。
     * @param commandValid 0x00控制包是否仍在有效期内；false时停止动作并撤销输出。
     * @param feedbackOnline 拨盘是否已收到首帧且反馈未超时。
     * @param frictionReady 双摩擦轮已稳定就绪；普通运动中失去就绪会暂停并保持位置。
     * @param fireAllowed 裁判包有效且主板剩余热量、允许发数均为正的发射许可。
     * @param feedMode false停止供弹并保持停止位置，true允许单发。
     * @param sequence 有效发射上升沿的累计计数；变化时产生本周期新请求，重复值不重发。
     * @param position 拨盘电机实际累计转子编码器计数，不是输出轴角度。
     * @param rpm 拨盘电机原始反馈转子速度，rpm。
     * @param current 拨盘电机反馈电流，M3508原始码，用于堵转检测。
     * @param now 本周期HAL毫秒时刻，允许uint32自然回绕。
     */
    void Process(bool enabled, bool commandValid, bool feedbackOnline, bool frictionReady, bool fireAllowed,
                 bool feedMode, uint32_t sequence, int64_t position, float rpm, int current, uint32_t now);
    /**
     * @brief 用新测速事件匹配待处理的单发延迟。
     * @details 先移除已超时请求，再将新序号的测速与最早未匹配命令对应；早于命令的测速不匹配，延迟包含主板转发和串口传输时间。
     * @param shot 最近一次新弹速事件；相同序号不会重复匹配延迟。
     * @param now 当前HAL毫秒时刻，用于清除等待测速已超时的请求。
     */
    void ObserveShot(const ShootSpeedFeedback &, uint32_t now); ///< 逐事件匹配命令至弹速反馈延迟。
    /**
     * @brief 清空单发测速延迟的统计和显示值。
     * @details 清样本窗口、均值方差、样本数和超时数；保留已经发出的待测速请求与当前机械动作。
     */
    void ClearDelayStatistics();
    /**
     * @brief 设置已经消费的发射上升沿计数。
     * @details 启动时将sequence作为基准，防止控制任务运行前已收到的旧触发在启动后补发；不改变机械状态。
     */
    void SetTriggerBaseline(uint32_t sequence) { singleSeen_ = sequence; } ///< 启动时消费已有触发，不补发。
private:
    static constexpr size_t LatencyCapacity = 8;
    struct SLatencyRequest { uint32_t startMs = 0; };
    std::array<SLatencyRequest, LatencyCapacity> latency_{};
    size_t latencyHead_ = 0, latencyTail_ = 0, latencyCount_ = 0;
    uint32_t shotSequenceSeen_ = 0;
    bool shotSequenceInitialized_ = false;
    SShootParam param_{};
    enum class EMotion { NONE, HOLD, POSITION, VELOCITY };
    EMotion motion_ = EMotion::NONE;
    CScurve trajectory_;
    SDialParam trajectoryParam_{};
    double trajectoryTarget_ = 0, savedTarget_ = 0;
    float trajectoryMaxRpm_ = 0;
    uint32_t trajectoryMs_ = 0, arrivedMs_ = 0, stateMs_ = 0, progressMs_ = 0;
    uint32_t dialBlockMs_ = 0, holdBlockMs_ = 0, singleSeen_ = 0;
    bool arrivedTiming_ = false, dialBlocking_ = false, holdBlocking_ = false, initialized_ = false;
    int64_t progressPosition_ = 0;
    /**
     * @brief 清空拨盘位置环和速度环的历史状态。
     * @details 在动作切换、停止或卸力时调用；不改变PID增益、输出限幅和校准零点。
     */
    void ResetDialPid();
    /**
     * @brief 取消拨盘轨迹并清理规划执行状态。
     * @details 清规划速度、加速度、阶段和到位计时；不直接修改机械校准零点，也不直接发送电流。
     */
    void ResetMotion();
    /**
     * @brief 按当前实际位置和速度建立拨盘轨迹。
     * @details kind选择位置或速度规划，位置单位为转子计数、速度单位rpm；动作开始时快照运动限制与到位参数，失败时进入FAULT并零电流。
     * @return 轨迹建立成功返回true，规划参数无效返回false。
     */
    bool BeginMotion(EMotion, double, int64_t, float, uint32_t);
    /**
     * @brief 按实际毫秒间隔推进拨盘轨迹。
     * @details 根据now与上次更新时间计算dt，更新规划计数、转子rpm、加速度、阶段及完成标志；不会自行发送电流。
     */
    void UpdateMotion(uint32_t);
    /**
     * @brief 生成平滑速度目标并计算拨盘电流。
     * @details targetRpm和rpm均为转子rpm，position为累计转子计数；需要时建立速度S曲线，将规划速度送入速度PID。
     * @return 拨盘电流原始码；轨迹建立失败时返回0。
     */
    int16_t SpeedControl(float, float, int64_t, uint32_t);
    /**
     * @brief 执行拨盘位置轨迹跟踪与串级PID控制。
     * @details target为累计转子计数；将规划位置误差换算为转子°送位置环，并叠加轨迹rpm前馈，再由速度环计算电流。
     * @return 拨盘电流原始码；轨迹建立失败时返回0。
     */
    int16_t PositionControl(double, int64_t, float, uint32_t);
    /**
     * @brief 保持指定拨盘位置。
     * @details 取消正在运行的轨迹，按target与实际累计计数的位置误差运行位置环和速度环；调用者负责限制保持许可与检测堵转。
     * @return 保持位置所需的电流原始码。
     */
    int16_t HoldControl(double, int64_t, float);
    /**
     * @brief 联合检查拨盘轨迹和机械反馈是否已稳定到位。
     * @details tolerance为累计转子计数容差；同时要求轨迹完成、位置误差和实际rpm达标，并连续满足快照中的稳定时长。
     * @return 完整到位条件稳定成立后返回true。
     */
    bool MoveArrived(int64_t, float, uint32_t, double);
    /**
     * @brief 检查发射运动是否堵转或长时间无进展。
     * @details 低速大电流连续达到阈值，或实际位置未达到最小有效位移而超过进展时限，任一成立即判定堵转。
     * @return 需要进入堵转卸力时返回true；本函数不直接改变状态。
     */
    bool MoveBlocked(uint32_t, int64_t, float, int);
    /**
     * @brief 进入拨盘堵转锁存并立即卸力。
     * @details 清轨迹、PID和待测速队列，将电流置0并取消保持许可，累计堵转次数；等待新的有效发射上升沿恢复，不自动反转。
     */
    void ReleaseJam();
    /**
     * @brief 停止当前拨盘动作并以实际位置更新目标。
     * @details position为累计转子计数；清轨迹和PID、零电流，撤销校准/保持输出许可，并清堵转连续计时。
     */
    void StopAt(int64_t);
    /**
     * @brief 登记一次已接受单发的起始时刻。
     * @details now为本板接受命令时的毫秒时刻；固定环形队列满时丢弃最旧项并计超时，不分配堆内存。
     */
    void QueueLatency(uint32_t);
    /**
     * @brief 将一个命令至测速反馈的延迟加入统计窗口。
     * @details delayMs单位ms，环形保留最近100项并计算均值、总体方差、最小/最大值和极差。
     */
    void UpdateDelayStatistics(SShotDelayStatistics &, uint32_t);
};

} // namespace my_engineer
