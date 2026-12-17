#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace my_engineer {
enum class EScurvePhase : uint8_t {
    IDLE, BRAKE, ACCEL_RISE, ACCEL_CONSTANT, ACCEL_FALL,
    CRUISE, DECEL_RISE, DECEL_CONSTANT, DECEL_FALL, COMPLETE
};

// 单轴限加加速度轨迹。位置、速度、加速度使用一致单位，时间为s；无动态内存。
class CScurve {
public:
    struct SLimits { double velocity, acceleration, deceleration, jerkTime; };
    struct SState {
        double position = 0, velocity = 0, acceleration = 0;
        EScurvePhase phase = EScurvePhase::IDLE;
        bool complete = true;
    };
    /**
     * @brief 取得当前S曲线规划状态。
     * @details 返回规划位置、速度、加速度、阶段及完成标志的只读引用；不推进轨迹时间。
     * @return 规划器当前状态的只读引用。
     */
    const SState &State() const { return state_; }
    /**
     * @brief 取得当前规划的预计总时长。
     * @details 用于动作超时计算；返回规划建立时的总时长，不是剩余时间。
     * @return 预计总时长，单位s。
     */
    double Duration() const { return duration_; }
    /**
     * @brief 取消当前轨迹并撤销规划速度。
     * @details 清空执行中的分段索引，将规划速度和加速度置0，标记为空闲且已完成；不直接驱动电机。
     */
    void Cancel() { state_.velocity = state_.acceleration = 0; state_.phase = EScurvePhase::IDLE; state_.complete = true; count_ = index_ = 0; }

    /**
     * @brief 建立从当前状态到指定位置的S曲线。
     * @details 位置、速度和limit使用一致单位；先处理实际速度制动，再规划加速、匀速和减速。短行程自动降低峰值速度，规划本身不消耗时间。
     * @return 参数有效并建立轨迹时返回true；参数无效返回false。
     */
    bool Position(double position, double velocity, double target, const SLimits &limit) {
        if (!Valid(position, velocity, target, limit)) return false;
        Begin(position, velocity);
        velocityMode_ = false;
        target_ = target;
        // 接管时先用实际速度计算限J制动距离，再规划到目标的静止到静止运动。
        const double brakeTime = AddVelocityChange(velocity, 0, limit.deceleration,
                                                   limit.jerkTime, EScurvePhase::BRAKE);
        const double start = position + 0.5 * velocity * brakeTime;
        const double direction = target >= start ? 1.0 : -1.0;
        const double distance = std::fabs(target - start);
        double peak = limit.velocity;
        if (MoveDistance(peak, limit) > distance) {
            double low = 0, high = peak;
            for (unsigned i = 0; i < 48; ++i) {
                const double mid = (low + high) * 0.5;
                if (MoveDistance(mid, limit) > distance) high = mid; else low = mid;
            }
            peak = (low + high) * 0.5;
        }
        AddVelocityChange(0, direction * peak, limit.acceleration, limit.jerkTime, EScurvePhase::ACCEL_RISE);
        if (peak > 0) Add(std::max(0.0, (distance - MoveDistance(peak, limit)) / peak), 0, EScurvePhase::CRUISE);
        AddVelocityChange(direction * peak, 0, limit.deceleration, limit.jerkTime, EScurvePhase::DECEL_RISE);
        FinishPlan();
        return true;
    }

    /**
     * @brief 建立过渡到指定速度的S曲线。
     * @details target是目标速度，limit规定最大速度、加减速度及jerk时间；换向时先停到0，到达目标速度后继续按该速度积分位置。
     * @return 参数及目标速度范围有效时返回true，否则返回false。
     */
    bool Velocity(double position, double velocity, double target, const SLimits &limit) {
        if (!Valid(position, velocity, target, limit) || std::fabs(target) > limit.velocity) return false;
        Begin(position, velocity);
        velocityMode_ = true;
        target_ = target;
        // 真正换向时先停到0；同向减速采用减速度限制。
        if (velocity * target < 0) {
            AddVelocityChange(velocity, 0, limit.deceleration, limit.jerkTime, EScurvePhase::BRAKE);
            velocity = 0;
        }
        const bool speedingUp = std::fabs(target) > std::fabs(velocity);
        AddVelocityChange(velocity, target, speedingUp ? limit.acceleration : limit.deceleration,
                          limit.jerkTime, speedingUp ? EScurvePhase::ACCEL_RISE : EScurvePhase::DECEL_RISE);
        FinishPlan();
        return true;
    }

    /**
     * @brief 按实际经过时间推进S曲线。
     * @details dt单位s，可一次跨越多个分段；逐段积分位置、速度与加速度。非正或非有限dt不推进，结束后更新完成状态。
     */
    void Step(double dt) {
        if (!std::isfinite(dt) || dt <= 0) return;
        while (index_ < count_ && dt > 0) {
            auto &segment = segments_[index_];
            const double step = std::min(dt, segment.duration - elapsed_);
            state_.phase = segment.phase;
            state_.position += state_.velocity * step + state_.acceleration * step * step * 0.5 + segment.jerk * step * step * step / 6;
            state_.velocity += state_.acceleration * step + segment.jerk * step * step * 0.5;
            state_.acceleration += segment.jerk * step;
            elapsed_ += step;
            dt -= step;
            if (elapsed_ >= segment.duration - 1e-12) { ++index_; elapsed_ = 0; }
        }
        if (index_ == count_) {
            state_.complete = true;
            state_.acceleration = 0;
            state_.phase = EScurvePhase::COMPLETE;
            state_.velocity = velocityMode_ ? target_ : 0;
            if (velocityMode_) state_.position += state_.velocity * dt;
            else state_.position = target_;
        }
    }
private:
    struct SSegment { double duration = 0, jerk = 0; EScurvePhase phase = EScurvePhase::IDLE; };
    std::array<SSegment, 10> segments_ {};
    unsigned count_ = 0, index_ = 0;
    double elapsed_ = 0, duration_ = 0, target_ = 0;
    bool velocityMode_ = false;
    SState state_ {};
    /**
     * @brief 检查轨迹输入与运动限制是否可用。
     * @details 要求初始状态和目标为有限数，速度/加速度/减速度上限及jerk时间均为有限正值；不检查实际机械行程。
     * @return 全部输入满足数值要求时返回true。
     */
    static bool Valid(double p, double v, double target, const SLimits &l) {
        return std::isfinite(p) && std::isfinite(v) && std::isfinite(target) &&
            std::isfinite(l.velocity) && l.velocity > 0 && std::isfinite(l.acceleration) && l.acceleration > 0 &&
            std::isfinite(l.deceleration) && l.deceleration > 0 && std::isfinite(l.jerkTime) && l.jerkTime > 0;
    }
    /**
     * @brief 重置分段记录并设置规划起始状态。
     * @details 保存初始位置和速度，清空累计规划时间及执行索引，将初始加速度设为0，供位置或速度规划继续添加分段。
     */
    void Begin(double position, double velocity) {
        count_ = index_ = 0; elapsed_ = duration_ = 0;
        state_ = {position, velocity, 0, EScurvePhase::IDLE, false};
    }
    /**
     * @brief 追加一个恒定jerk的轨迹分段。
     * @details time单位s，jerk单位为位置单位/s³，phase标记该段用途；忽略近零时长，并将有效时长计入总规划时间。
     */
    void Add(double time, double jerk, EScurvePhase phase) {
        if (time <= 1e-12) return;
        segments_[count_++] = {time, jerk, phase};
        duration_ += time;
    }
    /**
     * @brief 估算指定速度变化所需的S曲线时间。
     * @details 根据速度变化量delta、加速度上限和jerk爬升时间，计算带恒加速度段或短行程三角加速度段的时间。
     * @return 完成该次速度变化的时间，单位s。
     */
    static double ChangeTime(double delta, double acceleration, double jerkTime) {
        const double jerk = acceleration / jerkTime;
        const double tj = std::min(jerkTime, std::sqrt(std::fabs(delta) / jerk));
        return tj > 0 ? 2 * tj + std::max(0.0, std::fabs(delta) / (jerk * tj) - tj) : 0;
    }
    /**
     * @brief 计算从静止加速至峰值再减速到静止的距离。
     * @details 分别采用加速和减速限制计算时间，按平均速度积分；用于判断给定行程是否足以达到候选峰值速度。
     * @return 完整加减速所需的位置距离，单位与轨迹位置一致。
     */
    static double MoveDistance(double v, const SLimits &l) {
        return 0.5 * v * (ChangeTime(v, l.acceleration, l.jerkTime) + ChangeTime(v, l.deceleration, l.jerkTime));
    }
    /**
     * @brief 将一次速度变化展开为限jerk分段。
     * @details 从from过渡到to，依次追加加速度爬升、恒加速度、加速度回落段；自动确定方向，制动过程统一标记为BRAKE。
     * @return 本次速度过渡的总时长，单位s。
     */
    double AddVelocityChange(double from, double to, double acceleration, double jerkTime, EScurvePhase phase) {
        const double delta = to - from, magnitude = std::fabs(delta);
        if (magnitude == 0) return 0;
        const double jerk = acceleration / jerkTime;
        const double tj = std::min(jerkTime, std::sqrt(magnitude / jerk));
        const double ta = std::max(0.0, magnitude / (jerk * tj) - tj);
        const double signedJerk = std::copysign(jerk, delta);
        const bool braking = phase == EScurvePhase::BRAKE;
        Add(tj, signedJerk, phase);
        Add(ta, 0, braking ? phase : static_cast<EScurvePhase>(static_cast<unsigned>(phase) + 1));
        Add(tj, -signedJerk, braking ? phase : static_cast<EScurvePhase>(static_cast<unsigned>(phase) + 2));
        return 2 * tj + ta;
    }
    /**
     * @brief 处理无需运动的空轨迹。
     * @details 没有有效分段时直接标记完成；位置模式吸附到目标位置，速度模式设置目标速度。有分段时由Step负责推进。
     */
    void FinishPlan() {
        if (!count_) { state_.complete = true; state_.phase = EScurvePhase::COMPLETE; state_.acceleration = 0;
            if (velocityMode_) state_.velocity = target_; else { state_.position = target_; state_.velocity = 0; } }
    }
};
}
