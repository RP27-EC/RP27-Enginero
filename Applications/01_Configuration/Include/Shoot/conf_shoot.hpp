/**
 * @file conf_shoot.hpp
 * @brief 发射机构唯一调参入口；shootConfig可通过调试器在线修改，掉电不保存。
 * @details 位置/距离统一为拨盘最终输出轴角度°，速度与加速度仍为电机转子侧。
 *          位置误差为转子°，速度误差为转子rpm；不要直接套输出轴增益。
 *          例如calibrationBackoffDeg直接填10.0f就是拨盘输出轴回退10°，无需填写计数或转子角。
 *          位置/速度PID、转速限幅与电流限幅每周期读取；单发角度只在接纳新命令时使用。
 */
#pragma once
#include "Configuration.hpp"
#include "Shoot/algo_shoot_pid.hpp"
#include "Shoot/algo_shoot_speed.hpp"
#include <type_traits>

#define SHOOT_DIAL_GEAR_RATIO 71.26324462 ///< 电机转子圈数/拨盘输出轴圈数；含整个传动链，修改后重编译。
#define SHOOT_DIAL_BULLETS_PER_REV 5U ///< CAD拨盘转子有5组等距拨叶；输出轴一圈5弹位，单发360/5=72°，修改后重编译。
namespace my_engineer {
constexpr uint32_t SHOOT_CONTROL_PERIOD_MS = 1; ///< 发射任务周期ms；与PID的1ms采样一致，不独立改变。
constexpr float ShootControlDt = SHOOT_CONTROL_PERIOD_MS * 0.001f; ///< PID采样时间s，积分乘dt、微分除dt。
constexpr float DjiCurrentProtocolMax = 16384.0f; ///< M3508电流协议绝对上限，原始码
constexpr double DialCountsPerDeg = 8192.0 * SHOOT_DIAL_GEAR_RATIO / 360.0; ///< 输出轴1°对应转子累计计数。
/**
 * @brief 把拨盘输出轴角度换算为电机累计编码器计数。
 * @details 输入deg单位为最终拨盘输出轴°，内部乘总减速比与每转8192计数；调用者直接填写机械实际角度。
 * @return 对应的转子累计计数，保留小数精度。
 */
inline double DialDegToCounts(double deg) { return deg * DialCountsPerDeg; }
/**
 * @brief 把电机累计编码器计数换算为拨盘输出轴角度。
 * @details 输入counts为转子累计计数或计数差，内部除以总传动换算系数；正负号与输入一致。
 * @return 拨盘最终输出轴角度，单位°。
 */
inline double DialCountsToDeg(double counts) { return counts / DialCountsPerDeg; }

struct SPidParam {
    float kp;
    float ki;
    float kd;
    float integralLimit;
    float outputLimit;
};
struct SFrictionParam {
    int32_t baseRpm = 4000; ///< 双轮固定目标转速幅值rpm；默认关闭自适应
    float driverMaxRpm = 9000.0f; ///< 允许的转子目标转速上限rpm；基础转速与自适应转速均不得越过。
    float currentLimit = 8000.0f; ///< 双轮最终电流绝对限幅，M3508原始码；包含PID与差速叠加后的输出。
    float leftDirection = -1.0f; ///< 左轮出弹方向，相对原始CAN反馈坐标，只能+1或-1；同时作用于反馈与输出。
    float rightDirection = 1.0f; ///< 右轮出弹方向，相对原始CAN反馈坐标，只能+1或-1；
    SPidParam leftPid {20, 3, 0.05f, 3000, 8000}; ///< 左轮速度PID：Kp/Ki/Kd/积分限幅/电流限幅，rpm→电流码。
    SPidParam rightPid {20, 3, 0.05f, 3000, 8000}; ///< 右轮速度PID，字段顺序同上；与左轮独立保存积分。
    bool differenceEnabled = true; ///< 差速校正开关；仅双轮都超过differenceMinRpm才启用，关闭不影响独立速度环。
    SPidParam differencePid {0.5f, 0.2f, 0, 200, 500}; ///< 差速PID：归一化左减右rpm→差动电流码，左加右减后再限流。
    float differenceFilterTimeS = 0.02f; ///< 左减右差速一阶低通时间常数s；越大越平滑，0表示不滤波。
    float differenceMinRpm = 4000.0f; ///< 差速补偿起始门槛rpm；采用严格大于判定，两轮恰好4000时不会开启补偿。
    float readyErrorRpm = 100.0f; ///< 双轮分别相对当前目标的允许速度误差rpm；均满足后开始就绪计时。
    uint32_t readyStableMs = 30; ///< 双轮速度连续进入误差带的时间ms；偏离即重新计时。
    uint32_t startupGraceMs = 500; ///< 开轮起转宽限ms；结束后进入NORMAL并启用摩擦轮堵转检查。
    int32_t blockSpeedRpm = 100; ///< 堵转低速门槛rpm；与反馈电流大于等于阈值共同成立才计时。
    int32_t blockCurrent = 2000; ///< 摩擦轮堵转反馈电流幅值门槛，M3508原始码；不是指令电流。
    int32_t boostCurrent = 8000; ///< 摩擦轮解堵脉冲电流幅值，原始码；最终受currentLimit限制。
    uint32_t blockConfirmMs = 200; ///< 低速大电流连续确认ms；任一条件消失即清零计时。
    uint32_t boostMs = 800; ///< 一次摩擦轮解堵脉冲持续ms；此期间摩擦轮不就绪，拨盘暂停。
    uint32_t recoveryMs = 500; ///< 摩擦轮解堵后闭环恢复等待ms；结束后重新检查就绪。
    uint32_t maxAttempts = 3; ///< 每次开轮允许的摩擦轮解堵脉冲次数；耗尽后继续限流速度闭环，不撤销开轮请求；
};
struct SDialParam {
    float jamReverseMotorRpm = 500.0f; ///< 堵转反转速度幅值，电机转子rpm；目标方向与正常供弹相反。
    uint32_t jamReverseDurationMs = 400; ///< 从首次下发反转目标起连续运行ms，不因未达到目标速度延长。
    uint32_t jamReleasedMs = 500; ///< 最终失败或保持堵转后的零电流异常时长ms；结束不自动发弹。
    uint32_t retryFrictionWaitMs = 1000; ///< 反转结束后等待摩擦轮重新就绪的最长ms，到期卸力。
    uint32_t retryForwardTimeoutMs = 1500; ///< 唯一一次原目标重试的总时长上限ms，包含重试中轮速暂停。
    float direction = 1.0f; ///< 供弹方向，相对转子原始反馈坐标，只能+1/-1；角度距离全部填正值。
    float speedLimitRpm = 5000.0f; ///< 拨盘转子速度绝对上限rpm；位置动作还受位置PID输出限幅约束，默认实际上限3000。
    float currentLimit = 16000.0f; ///< 拨盘最终电流限幅，M3508原始码；堵转卸力时强制0，不受位置保持控制。
    SPidParam positionPid {9, 2, 0, 300, 3000}; ///< 位置外环：转子角误差°→转子rpm
    SPidParam speedPid {15, 2, 0, 4000, 16000}; ///< 速度内环：转子rpm→电流原始码
    float singleAdvanceDeg = 360.0f / SHOOT_DIAL_BULLETS_PER_REV; ///< 一次单发最终拨盘前进角°，默认72；以本次实际位置为起点。
    float calibrationSpeedRpm = 700.0f; ///< 校准寻基准转子速度幅值rpm，沿direction运行，直接由速度PID闭环，不使用轨迹规划。
    float calibrationStallCurrent = 3000.0f; ///< 校准顶紧的反馈电流幅值门槛，原始码；该顶紧属于正常校准事件。
    float calibrationStallSpeedRpm = 20.0f; ///< 校准顶紧低速门槛，转子rpm；与大电流同时满足才计时。
    uint32_t calibrationStallConfirmMs = 2000; ///< 校准顶紧连续确认ms抖动时重新计时。
    uint32_t calibrationSeekTimeoutMs = 800000; ///< 校准寻找机械基准最长ms
    float calibrationBackoffDeg = 0.04933294f; ///< 顶紧后最终拨盘反向回退角°
    uint32_t calibrationBackoffTimeoutMs = 1500; ///< 校准回退实际耗时上限ms；从进入回退状态计时，不叠加预计轨迹时长。
    float calibrationArrivedDeg = 0.02466647f; ///< 回退到位输出轴容差°
    float progressMinDeg = 0.6166617f; ///< 更新运动进展时钟的最小输出轴位移°，约0.61666；取绝对位移。
    float progressFraction = 0.01f; ///< 最小进展占本次单发角度的比例，无单位；与progressMinDeg取较大值。
    float blockCurrent = 15000.0f; ///< 正常发射堵转反馈电流幅值门槛，原始码；大于该值且低速才计时。
    float blockSpeedRpm = 20.0f; ///< 正常发射堵转低速门槛，转子rpm；不用于校准顶紧识别。
    uint32_t blockConfirmMs = 3000; ///< 正常发射低速大电流确认ms；首次确认后反转并仅重试一次，再次失败卸力。
    uint32_t moveTimeoutMs = 800; ///< 没有达到最小有效进展的最长ms；到期按首次堵转处理；重试阶段再次到期则卸力。
    float arrivedSpeedRpm = 30.0f; ///< 实际转子速度低于此幅值才允许判定到位，rpm。
    uint32_t arrivedStableMs = 20; ///< 实际位置和速度同时满足后的连续到位确认ms；不依赖规划状态。
    float arrivedDeg = 0.42097438f; ///< 单发到位输出轴角容差°
    float holdBlockDeg = 0.84194875f; ///< 保持位置偏差门槛，输出轴°
    float holdBlockCurrent = 1500.0f; ///< 保持位置堵转的反馈电流幅值门槛，原始码；与发射堵转门槛分开。
    uint32_t holdBlockMs = 500; ///< 保持偏差且大电流连续确认ms，确认后直接卸力，异常保持jamReleasedMs后等待新沿。
    uint32_t shotFeedbackTimeoutMs = 1000; ///< 接受单发后等待新弹速值的最长ms；超时只记延迟失败，不自动补发。
};
/** @brief 发射热量门槛；只使用主板当前剩余热量，不进行本地冷却估算或发射预扣。 */
struct SHeatParam {
    uint16_t minimumRemainingHeat = 100; ///< 允许接纳单发的剩余热量门槛，单位沿用裁判热量；严格大于才允许，等于100拒绝，必须大于0。
};
struct SShootParam {
    SFrictionParam friction; ///< 左右摩擦轮固定转速、差速和解堵参数。
    SDialParam dial; ///< 拨盘直接双环位控、校准、到位与堵转参数；位置全部输出轴°。
    SHeatParam heat; ///< 新单发的主板热量许可；摩擦轮开轮和已接纳单发不受此门槛中途撤销。
    ShootSpeedConfig adaptive {
        false, ///< enabled：默认关闭弹速自适应；统计仍工作，改true后按新弹速值逐次学习。
        20, ///< step_up_rpm：低于目标死区时每个新测速升速rpm，不会因重复串口包重复调节。
        50, ///< step_down_rpm：高于目标死区时每个新测速降速rpm。
        7000, ///< max_speed_rpm：自适应最高目标rpm，同时受摩擦轮驱动最大转速约束。
        0.2f, ///< margin_m_s：相对限速预留的弹速余量m/s；目标=限速-余量。
        0.1f, ///< deadband_m_s：目标弹速上下调节死区m/s；范围内保持当前轮速。
        16.5f, ///< fallback_limit_m_s：配置弹速上限m/s；现有0x02没有限速字段，使用此值。
        100, ///< feedback_timeout_ms：新测速事件对自适应的接收新鲜度ms；旧值重复不会续期。
        30, ///< settle_time_ms：允许学习前摩擦轮稳定等待ms；转速调整后重新计时。
        1000, ///< max_sample_age_ms：允许采用的测速样本最大年龄ms，以本板接收时刻计算。
        0.0f, ///< statistics_min_m_s：弹速有效范围下限m/s；0及负值始终排除，不建立去重基准。
        20.0f ///< statistics_max_m_s：弹速有效范围上限m/s；NaN/Inf及超范围值不计事件。
    };
    uint32_t headOnlineConfirmMs = 200; ///< 两摩擦轮持续在线确认装头的时间ms；单轮离线立即撤销装头状态。
    uint32_t motorTimeoutMs = 100; ///< 单台CAN反馈超时ms；未收首帧即离线，时间戳0可以是真实首帧。
};
extern volatile SShootParam shootConfig; ///< RAM在线调参对象；
class CModFriction;
class CModDial;
extern CModFriction shootFriction;
extern CModDial shootDial;
/**
 * @brief 初始化发射模块并启动其CAN接口。
 * @details 检查参数及三台已注册M3508的CAN1绑定，初始化摩擦轮统计并启动CAN1；本函数不下发运动电流。
 * @return 初始化成功返回APP_OK；参数、绑定或CAN启动失败返回APP_ERROR。
 */
EAppStatus InitShoot(); ///< 绑定现有设备并启动CAN1，不使能任何发射电流。
/**
 * @brief 检查整组发射参数的数值与约束关系。
 * @details 验证有限值、正负范围、PID、方向、时长及校准回退容差等条件；只判定配置，不改参数或机构状态。
 * @return 整组配置可用于当前控制计算时返回true。
 */
bool ValidShootParam(const SShootParam &p);
/** @brief 验证摩擦轮自身PID/限流和弹速参数，拨盘调参不参与；有效返回true。 */
bool ValidFrictionParam(const SShootParam &p);
/** @brief 验证拨盘自身运动与校准参数，摩擦轮调参不参与；有效返回true。 */
bool ValidDialParam(const SShootParam &p);
/**
 * @brief 将调参结构同步到一个PID实例。
 * @details 采用机构允许上限与配置输出上限的较小值，采样周期使用ShootControlDt；参数未变化时PID内部状态保持。
 */
void SyncPid(PID_Controller_t &pid, const SPidParam &p, float hardLimit);
/**
 * @brief 对控制量执行正负对称限幅。
 * @details limit应为已校验的非负幅值，value与limit使用相同单位；常用于速度或电流输出的最终约束。
 * @return 位于[-limit, limit]内的数值。
 */
inline float Limit(float value, float limit) { return std::clamp(value, -limit, limit); }
/**
 * @brief 计算允许uint32自然回绕的毫秒间隔。
 * @details now与then必须来自同一毫秒时基，采用无符号减法；用于小于半个uint32计时范围的动作与超时判断。
 * @return 从then到now经过的毫秒数。
 */
inline uint32_t ElapsedMsSince(uint32_t now, uint32_t then) { return now - then; }
/**
 * @brief 读取在线调参对象的一致快照。
 * @details 在短临界区内按字节复制volatile对象，避免任务切换时读到半更新参数；仅支持可平凡复制的数据结构。
 * @return 本周期使用的普通数据副本，不修改原调参对象。
 */
template<class T> T ReadTuning(const volatile T &source) {
    static_assert(std::is_trivially_copyable<T>::value, "Tuning must be plain data");
    T result;
    auto dst = reinterpret_cast<unsigned char *>(&result);
    const auto src = reinterpret_cast<const volatile unsigned char *>(&source);
    taskENTER_CRITICAL();
    for (size_t i = 0; i < sizeof(T); ++i) dst[i] = src[i];
    taskEXIT_CRITICAL();
    return result;
}
static_assert(SHOOT_DIAL_GEAR_RATIO > 0 && SHOOT_DIAL_BULLETS_PER_REV > 0, "Invalid dial mechanism");
} // namespace my_engineer
