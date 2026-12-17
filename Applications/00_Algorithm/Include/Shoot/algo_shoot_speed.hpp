#ifndef SHOOT_SPEED_H
#define SHOOT_SPEED_H
#include <stdbool.h>
#include <stdint.h>

#define SHOOT_SPEED_STATISTICS_CAPACITY 100U // 统计窗口容量，发。

typedef struct {
    float mean_m_s; // 平均弹速，m/s。
    float variance_m2_s2; // 弹速方差，(m/s)^2。
    float observed_min_m_s, observed_max_m_s; ///< 已入窗样本的实际最小/最大弹速，m/s。
    float range_m_s; // 窗口内最高弹速减最低弹速，m/s。
    float min_m_s, max_m_s; // 当前窗口使用的弹速上下限，m/s。
    uint16_t count; // 有效样本数，发。
    uint16_t next; // 下次写入的样本下标。
    float samples_m_s[SHOOT_SPEED_STATISTICS_CAPACITY]; // 弹速样本，m/s。
} ShootSpeedStatistics;

typedef struct {
    bool enabled; // 弹速自适应开关。
    int32_t step_up_rpm; // 单次升速步长，rpm。
    int32_t step_down_rpm; // 单次降速步长，rpm。
    int32_t max_speed_rpm; // 自适应转速上限，rpm。
    float margin_m_s; // 弹速预留余量，m/s。
    float deadband_m_s; // 弹速调节死区，m/s。
    float fallback_limit_m_s; // 默认弹速上限，m/s。
    uint32_t feedback_timeout_ms; // 测速反馈超时，ms。
    uint32_t settle_time_ms; // 调速稳定时间，ms。
    uint32_t max_sample_age_ms; // 测速样本有效期，ms。
    float statistics_min_m_s; // 方差统计下限，m/s。
    float statistics_max_m_s; // 方差统计上限，m/s。
} ShootSpeedConfig;

typedef struct {
    float actual_m_s, limit_m_s; // 实测弹速、裁判限速，m/s。
    uint16_t sequence; // 测速序号。
    bool valid, limit_valid; // 弹速、限速有效标志。
    // received_ms：当前板收到测速事件的时刻，ms。
    // sample_ms：本板收到新弹速值的时刻，转发时保留数据年龄，ms。
    uint32_t received_ms, sample_ms; // 两个时间基准用于检查接收新鲜度和源样本年龄。
} ShootSpeedFeedback;

typedef struct {
    int32_t target_speed_rpm; // 摩擦轮目标转速，rpm。
    // actual_m_s：最近一次有效弹速反馈，m/s，无新有效样本时保持。
    // target_m_s：扣除余量后的目标弹速，m/s。
    // limit_m_s：有效限速或离线回退限速，m/s。
    float actual_m_s, target_m_s, limit_m_s; // 弹速自适应使用的三个速度量。
    uint32_t adjusted_count; // 累计调速次数，次。
    uint32_t stable_since_ms; // 转速稳定计时起点，ms。
    uint16_t sequence; // 测速序号。
    bool sequence_seen; // 测速序号已记录。
    bool learning; // 自适应调速许可。
    bool feedback_valid; // 测速反馈有效。
    bool config_valid; // 自适应参数有效。
    int32_t manual_speed_rpm; // 上次基础转速，rpm。
    bool initialized; // 基础转速已初始化。
    ShootSpeedStatistics statistics; // 最近弹速统计。
} ShootSpeedState;

/**
 * @brief 初始化弹速自适应与统计运行状态。
 * @details 清零目标转速、学习状态、测速事件记录及统计窗口；只操作传入对象，不设置机构使能。空指针直接返回。
 * @param state 弹速自适应的独立运行状态结构。
 */
void ShootSpeed_Init(volatile ShootSpeedState *state); // 清空自适应状态。
/**
 * @brief 清除弹速历史并消费当前缓存测速。
 * @details 清空统计及最近显示弹速，保留已学习目标转速；当前测速有效时记录其序号，避免清零后旧样本再次入窗。
 * @param state 当前弹速自适应状态。只清统计窗口与最近实测弹速，保留已学习转速。
 * @param feedback 当前缓存的测速事件。清除时记录其序号，防止旧样本重新入窗。
 */
void ShootSpeed_ClearHistory(volatile ShootSpeedState *state, const ShootSpeedFeedback *feedback);
/**
 * @brief 将一个有效弹速加入最近100个样本的统计窗口。
 * @details 拒绝非有限值、非正值和过滤范围外值；环形覆盖最旧样本，重新计算均值、总体方差、极差和实际最小/最大弹速。
 * @param statistics 最近100发弹速的环形统计窗口。
 * @param speed_m_s 本次新样本弹速，m/s。
 */
void ShootSpeed_UpdateStatistics(volatile ShootSpeedStatistics *statistics,
    float speed_m_s); // 更新弹速均值、方差与极差。
/**
 * @brief 更新目标轮速、弹速统计和自适应学习状态。
 * @details 每周期调用；新测速按序号只消费一次，统计独立于自适应开关。只有学习许可、反馈时效和稳定等待均满足时，才按弹速误差调整目标rpm。
 * @param state 弹速自适应的独立运行状态结构。
 * @param config 本周期读取的在线配置快照，避免计算中读取到半更新参数。
 * @param base_rpm 人工设置的摩擦轮基础转速，rpm。
 * @param driver_max_rpm 驱动允许的摩擦轮最大转子转速，rpm。
 * @param feedback 本板识别的新弹速事件，包含弹速、序号和时间戳。
 * @param ready 外部给出的摩擦轮就绪/可学习许可。
 * @param now_ms 当前单调毫秒时刻，用于测速新鲜度和调速稳定时间判定。
 */
void ShootSpeed_Update(volatile ShootSpeedState *state, const ShootSpeedConfig *config,
    int32_t base_rpm, float driver_max_rpm, const ShootSpeedFeedback *feedback,
    bool ready, uint32_t now_ms); // 按新测速调整目标转速。
#endif
