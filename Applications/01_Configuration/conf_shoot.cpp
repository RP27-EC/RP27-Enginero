/** @file conf_shoot.cpp @brief 发射配置实例、PID参数同步和设备/CAN绑定。 */
#include "Shoot/conf_shoot.hpp"
#include "Shoot/mod_shoot.hpp"
#include "conf_device.hpp"
namespace my_engineer {
volatile SShootParam shootConfig{};
CModFriction shootFriction;
CModDial shootDial;
namespace {
/**
 * @brief 判断配置数值是否为有限正数。
 * @details 用于限制速度、角度和限幅等必须大于0的参数；NaN及无穷大均不通过。
 * @return 有限且大于0时返回true。
 */
bool Positive(float n) { return std::isfinite(n) && n > 0; }
/**
 * @brief 判断配置数值是否为有限非负数。
 * @details 用于允许0的增益、滤波时间或余量等参数；NaN及无穷大均不通过。
 * @return 有限且大于等于0时返回true。
 */
bool Nonnegative(float n) { return std::isfinite(n) && n >= 0; }
/**
 * @brief 检查毫秒时长是否适用于回绕计时。
 * @details 要求时长非0且小于0x80000000，避免超时阈值超过无符号时间差的半周期。
 * @return 时长满足约束时返回true。
 */
bool Duration(uint32_t n) { return n > 0 && n < 0x80000000U; }
/**
 * @brief 检查一组PID增益及限幅。
 * @details 比例、积分、微分和积分限幅均须有限且非负，输出限幅须为有限正数；不判断实机闭环是否稳定。
 * @return 参数数值可用于PID计算时返回true。
 */
bool ValidPid(const SPidParam &p) {
    return Nonnegative(p.kp) && Nonnegative(p.ki) && Nonnegative(p.kd) &&
        Nonnegative(p.integralLimit) && Positive(p.outputLimit);
}
}
/**
 * @brief 检查整组发射参数的数值与约束关系。
 * @details 验证有限值、正负范围、PID、方向、时长及校准回退容差等条件；只判定配置，不改参数或机构状态。
 * @return 整组配置可用于当前控制计算时返回true。
 */
bool ValidShootParam(const SShootParam &p) { return ValidFrictionParam(p) && ValidDialParam(p); }
/** @brief 仅验证摩擦轮闭环、自适应和反馈超时参数；拨盘参数错误不撤销有效开轮请求。 */
bool ValidFrictionParam(const SShootParam &p) {
    const auto &f=p.friction; const auto &a=p.adaptive;
    if (f.baseRpm < 0 || f.baseRpm > f.driverMaxRpm || !Positive(f.driverMaxRpm) || f.driverMaxRpm > 32767 ||
        !Positive(f.currentLimit) || f.currentLimit > DjiCurrentProtocolMax ||
        std::fabs(f.leftDirection) != 1 || std::fabs(f.rightDirection) != 1 ||
        !ValidPid(f.leftPid) || !ValidPid(f.rightPid) || !ValidPid(f.differencePid) ||
        !Nonnegative(f.differenceFilterTimeS) || !Nonnegative(f.differenceMinRpm) || !Positive(f.readyErrorRpm) ||
        !Duration(f.readyStableMs) || !Duration(f.startupGraceMs) || f.blockSpeedRpm <= 0 || f.blockCurrent <= 0 ||
        f.boostCurrent <= 0 || f.boostCurrent > DjiCurrentProtocolMax || !Duration(f.blockConfirmMs) ||
        !Duration(f.boostMs) || !Duration(f.recoveryMs) || f.maxAttempts > 100) return false;
    return Duration(p.headOnlineConfirmMs) && Duration(p.motorTimeoutMs) && a.step_up_rpm > 0 && a.step_down_rpm > 0 && a.max_speed_rpm > 0 && a.max_speed_rpm <= 32767 &&
        Nonnegative(a.margin_m_s) && Nonnegative(a.deadband_m_s) && Positive(a.fallback_limit_m_s) &&
        a.fallback_limit_m_s > a.margin_m_s && Duration(a.feedback_timeout_ms) && Duration(a.max_sample_age_ms) &&
        a.feedback_timeout_ms <= a.max_sample_age_ms && a.settle_time_ms <= a.max_sample_age_ms &&
        Nonnegative(a.statistics_min_m_s) && Positive(a.statistics_max_m_s) && a.statistics_max_m_s > a.statistics_min_m_s;
}
/** @brief 仅验证拨盘单发、校准、限流与反馈超时；摩擦轮的独立调参错误不进入本判定。 */
bool ValidDialParam(const SShootParam &p) {
    const auto &d=p.dial;
    if (!Positive(d.jamReverseMotorRpm) || d.jamReverseMotorRpm>d.speedLimitRpm ||
        !Duration(d.jamReverseDurationMs) || !Duration(d.jamReleasedMs) ||
        !Duration(d.retryFrictionWaitMs) || !Duration(d.retryForwardTimeoutMs) || std::fabs(d.direction) != 1 || !Positive(d.speedLimitRpm) || d.speedLimitRpm > 32767 ||
        !Positive(d.currentLimit) || d.currentLimit > DjiCurrentProtocolMax ||
        !ValidPid(d.positionPid) || !ValidPid(d.speedPid) || !Positive(d.singleAdvanceDeg) ||
        !Positive(d.calibrationSpeedRpm) || d.calibrationSpeedRpm > d.speedLimitRpm ||
        !Positive(d.calibrationStallCurrent) || !Positive(d.calibrationStallSpeedRpm) ||
        !Duration(d.calibrationStallConfirmMs) || !Duration(d.calibrationSeekTimeoutMs) ||
        !Positive(d.calibrationBackoffDeg) || !Positive(d.calibrationArrivedDeg) ||
        d.calibrationArrivedDeg >= d.calibrationBackoffDeg || !Duration(d.calibrationBackoffTimeoutMs) ||
        !Positive(d.progressMinDeg) || !Positive(d.progressFraction) || d.progressFraction > 1 ||
        !Positive(d.blockCurrent) || !Positive(d.blockSpeedRpm) || !Duration(d.blockConfirmMs) || !Duration(d.moveTimeoutMs) ||
        !Positive(d.arrivedSpeedRpm) || !Duration(d.arrivedStableMs) ||
        !Positive(d.arrivedDeg) || !Positive(d.holdBlockDeg) || !Positive(d.holdBlockCurrent) ||
        !Duration(d.holdBlockMs) || !Duration(d.shotFeedbackTimeoutMs) || !Duration(p.motorTimeoutMs) || p.heat.minimumRemainingHeat == 0) return false;
    return true;
}

/**
 * @brief 将调参结构同步到一个PID实例。
 * @details 采用机构允许上限与配置输出上限的较小值，采样周期使用ShootControlDt；参数未变化时PID内部状态保持。
 */
void SyncPid(PID_Controller_t &pid, const SPidParam &p, float hardLimit) {
    PID_UpdateParameters(&pid, p.kp, p.ki, p.kd, p.integralLimit,
                         std::fmin(p.outputLimit, hardLimit), ShootControlDt);
}
/**
 * @brief 初始化发射模块并启动其CAN接口。
 * @details 检查参数及三台已注册M3508的CAN1绑定，初始化摩擦轮统计并启动CAN1；本函数不下发运动电流。
 * @return 初始化成功返回APP_OK；参数、绑定或CAN启动失败返回APP_ERROR。
 */
EAppStatus InitShoot() {
    if (!ValidShootParam(ReadTuning(shootConfig))) return APP_ERROR;
    // 不重新注册电机：直接复用fricMotor_L/R和dialMotor，保留现有CAN1 ID1/2/4。
    if (fricMotor_L.GetCanInterfaceID() != EInterfaceID::INF_CAN1 ||
        fricMotor_R.GetCanInterfaceID() != EInterfaceID::INF_CAN1 ||
        dialMotor.GetCanInterfaceID() != EInterfaceID::INF_CAN1) return APP_ERROR;
    const auto found = InterfaceIDMap.find(EInterfaceID::INF_CAN1);
    if (found == InterfaceIDMap.end() || found->second->interfaceType != CInfBase::EInfType::INF_CAN) return APP_ERROR;
    shootFriction.Init();
    if (found->second->interfaceStatus != APP_BUSY && found->second->StartTransfer() != APP_OK) return APP_ERROR;
    return APP_OK;
}
} // namespace my_engineer
