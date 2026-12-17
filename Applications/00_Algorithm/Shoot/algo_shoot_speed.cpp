#include "Shoot/algo_shoot_speed.hpp"
#include <math.h>
#include <string.h>

#define SHOOT_SPEED_MAX_RPM 32767 // 速度指令上限，rpm。

// 上电清空调速状态和弹速统计窗口。
/**
 * @brief 初始化弹速自适应与统计运行状态。
 * @details 清零目标转速、学习状态、测速事件记录及统计窗口；只操作传入对象，不设置机构使能。空指针直接返回。
 * @param state 当前摩擦轮弹速自适应运行态，修改后供下一周期继续使用。
 */
void ShootSpeed_Init(volatile ShootSpeedState *state)
{
    if (state != nullptr) { memset((void *)state, 0, sizeof(*state)); }
}

/**
 * @brief 清空弹速统计窗口的有效记录。
 * @details 重置样本数量、环形写入位置、均值、方差、极差及实际极值；不修改统计过滤范围或已学习的目标轮速。
 */
static void ClearStatistics(volatile ShootSpeedStatistics &statistics)
{
    // 重置窗口和写入位置，旧样本作废；后续样本从头覆盖。
    statistics.count = 0;
    statistics.next = 0;
    statistics.mean_m_s = 0.0f;
    statistics.variance_m2_s2 = 0.0f;
    statistics.range_m_s = 0.0f;
    statistics.observed_min_m_s = statistics.observed_max_m_s = 0.0f;
}

/**
 * @brief 清除弹速历史并消费当前缓存测速。
 * @details 清空统计及最近显示弹速，保留已学习目标转速；当前测速有效时记录其序号，避免清零后旧样本再次入窗。
 */
void ShootSpeed_ClearHistory(volatile ShootSpeedState *state, const ShootSpeedFeedback *feedback)
{
    if (state == nullptr) { return; }
    ClearStatistics(state->statistics);
    state->actual_m_s = 0.0f;
    if (feedback != nullptr && feedback->valid) {
        state->sequence = feedback->sequence;
        state->sequence_seen = true;
    }
}

// 更新最近100发有效弹速的均值、总体方差和极差。
/**
 * @brief 将一个有效弹速加入最近100个样本的统计窗口。
 * @details 拒绝非有限值、非正值和过滤范围外值；环形覆盖最旧样本，重新计算均值、总体方差、极差和实际最小/最大弹速。
 * @param statistics 最近100发弹速的环形统计窗口。
 * @param speed_m_s 本次新样本弹速，m/s。
 */
void ShootSpeed_UpdateStatistics(volatile ShootSpeedStatistics *statistics, float speed_m_s)
{
    uint16_t i; // 数组元素或字节索引，从0开始。
    // sum：统计窗口中各弹速相对首样本的差值和，m/s。
    // squared_error：样本相对均值偏差平方的累计和，m²/s²。
    // mean：本统计窗口弹速均值，m/s。
    // origin：本统计窗口首个弹速样本，作为求均值的数值基准，m/s。
    float sum = 0.0f, squared_error = 0.0f, mean, origin;
    if (statistics == nullptr || !(speed_m_s > 0.0f) || !isfinite(speed_m_s)) { return; }
    if (!(speed_m_s >= statistics->min_m_s && speed_m_s <= statistics->max_m_s)) { return; }
    statistics->samples_m_s[statistics->next] = speed_m_s;
    statistics->next = (uint16_t)((statistics->next + 1U) % SHOOT_SPEED_STATISTICS_CAPACITY);
    if (statistics->count < SHOOT_SPEED_STATISTICS_CAPACITY) { statistics->count++; }
    origin = statistics->samples_m_s[0];
    float lowest = origin, highest = origin;
    for (i = 0U; i < statistics->count; i++) {
        const float sample = statistics->samples_m_s[i];
        sum += sample - origin;
        if (sample < lowest) lowest = sample;
        if (sample > highest) highest = sample;
    }
    mean = origin + sum / statistics->count;
    for (i = 0U; i < statistics->count; i++) {
        float error = statistics->samples_m_s[i] - mean; // 当前弹速样本相对窗口均值的偏差，m/s。
        squared_error += error * error;
    }
    statistics->mean_m_s = mean;
    statistics->variance_m2_s2 = squared_error / statistics->count;
    statistics->range_m_s = highest - lowest;
    statistics->observed_min_m_s = lowest;
    statistics->observed_max_m_s = highest;
}

/**
 * @brief 更新目标轮速、弹速统计和自适应学习状态。
 * @details 每周期调用；新测速按序号只消费一次，统计独立于自适应开关。只有学习许可、反馈时效和稳定等待均满足时，才按弹速误差调整目标rpm。
 * @param state 当前摩擦轮弹速自适应运行态，修改后供下一周期继续使用。
 * @param config 本周期读取的在线配置快照，避免计算中读取到半更新参数。
 * @param base_rpm 人工设置的摩擦轮基础转速，rpm。
 * @param driver_max_rpm 驱动允许的摩擦轮最大转子转速，rpm。
 * @param feedback 当前可用的裁判测速事件，含来源采样与转发接收时间。
 * @param ready 摩擦轮已进入可学习条件的许可，函数内还校验开关与配置。
 * @param now_ms 当前单调毫秒时刻，用于测速新鲜度和调速稳定时间判定。
 */
void ShootSpeed_Update(volatile ShootSpeedState *state, const ShootSpeedConfig *config,
    int32_t base_rpm, float driver_max_rpm, const ShootSpeedFeedback *feedback,
    bool ready, uint32_t now_ms)
{
    // maximum：综合驱动量程和配置后允许的最高目标转速，rpm。
    // target：本周期准备采用的摩擦轮目标转子转速，rpm。
    int32_t maximum, target;
    bool new_shot = false; // 测速序号是否变化；仅新发事件能触发一次调速。
    if (state == nullptr || config == nullptr) { return; }
    maximum = config->max_speed_rpm;
    if (maximum < 0) { maximum = 0; }
    if (maximum > SHOOT_SPEED_MAX_RPM) { maximum = SHOOT_SPEED_MAX_RPM; }
    // 按驱动量程限制目标转速。
    if (!(driver_max_rpm > 0.0f && driver_max_rpm <= SHOOT_SPEED_MAX_RPM)) { maximum = 0; }
    else if (driver_max_rpm < maximum) { maximum = (int32_t)driver_max_rpm; }
    state->config_valid = config->max_sample_age_ms > 0U && config->max_sample_age_ms < 0x80000000U && maximum > 0 && config->step_up_rpm > 0 &&
        config->step_up_rpm <= SHOOT_SPEED_MAX_RPM &&
        config->step_down_rpm > 0 && config->step_down_rpm <= SHOOT_SPEED_MAX_RPM &&
        config->margin_m_s >= 0.0f && config->margin_m_s < 655.0f &&
        config->deadband_m_s >= 0.0f && config->deadband_m_s < 655.0f &&
        config->fallback_limit_m_s > config->margin_m_s && config->fallback_limit_m_s < 655.0f &&
        config->feedback_timeout_ms > 0U && config->feedback_timeout_ms <= config->max_sample_age_ms &&
        config->settle_time_ms <= config->max_sample_age_ms;
    if (!state->initialized || base_rpm != state->manual_speed_rpm || !config->enabled) {
        state->target_speed_rpm = base_rpm;
        state->manual_speed_rpm = base_rpm;
        state->stable_since_ms = now_ms;
        state->initialized = true;
    }
    target = state->target_speed_rpm;
    if (target < 0) { target = 0; }
    if (target > maximum) { target = maximum; }
    if (target != state->target_speed_rpm) { state->stable_since_ms = now_ms; }
    state->target_speed_rpm = target;
    state->feedback_valid = feedback != nullptr && feedback->valid &&
        feedback->actual_m_s > 0.0f && feedback->actual_m_s < 655.0f &&
        (uint32_t)(now_ms - feedback->received_ms) < config->feedback_timeout_ms &&
        (uint32_t)(now_ms - feedback->sample_ms) < config->max_sample_age_ms;
    state->limit_m_s = feedback != nullptr && feedback->limit_valid &&
        (uint32_t)(now_ms - feedback->received_ms) < config->feedback_timeout_ms &&
        feedback->limit_m_s > 0.0f && feedback->limit_m_s < 655.0f ?
        feedback->limit_m_s : config->fallback_limit_m_s;
    state->target_m_s = state->limit_m_s - config->margin_m_s;
    // 统计范围变化后清空旧窗口。写入无效范围时只暂停统计。
    auto &statistics = state->statistics; // 最近100发有效弹速的环形窗口。
    const float min_m_s = config->statistics_min_m_s; // 统计下限，m/s。
    const float max_m_s = config->statistics_max_m_s; // 统计上限，m/s。
    if (statistics.min_m_s != min_m_s || statistics.max_m_s != max_m_s) {
        statistics.min_m_s = min_m_s;
        statistics.max_m_s = max_m_s;
        ClearStatistics(statistics);
    }
    const bool statistics_range_valid = min_m_s >= 0.0f && max_m_s > min_m_s && max_m_s < 655.0f;
    // 按测速序号更新弹速统计。
    if (feedback != nullptr && feedback->valid &&
        (!state->sequence_seen || feedback->sequence != state->sequence)) {
        new_shot = true;
        state->sequence = feedback->sequence;
        state->sequence_seen = true;
        if (state->feedback_valid) { state->actual_m_s = feedback->actual_m_s; }
        // 统计使用样本有效期，允许计入已超过实时调速超时的有效样本。
        if (statistics_range_valid &&
            (uint32_t)(now_ms - feedback->received_ms) < config->max_sample_age_ms &&
            (uint32_t)(now_ms - feedback->sample_ms) < config->max_sample_age_ms) {
            ShootSpeed_UpdateStatistics(&statistics, feedback->actual_m_s);
        }
    }
    ready = ready && config->enabled && state->config_valid;
    if (ready && !state->learning) { state->stable_since_ms = now_ms; }
    state->learning = ready;
    if (!ready || !new_shot || !state->feedback_valid || !(state->target_m_s > 0.0f)) { return; }
    // 使用转速稳定后的测速调整目标。
    if ((uint32_t)(now_ms - state->stable_since_ms) < config->settle_time_ms ||
        (uint32_t)(now_ms - feedback->sample_ms) >
        (uint32_t)(now_ms - state->stable_since_ms) - config->settle_time_ms) { return; }
    if (state->actual_m_s > state->target_m_s + config->deadband_m_s) { target -= config->step_down_rpm; }
    else if (state->actual_m_s < state->target_m_s - config->deadband_m_s) { target += config->step_up_rpm; }
    if (target < 0) { target = 0; }
    if (target > maximum) { target = maximum; }
    if (target != state->target_speed_rpm) {
        state->target_speed_rpm = target;
        state->stable_since_ms = now_ms;
        state->adjusted_count++;
    }
}
