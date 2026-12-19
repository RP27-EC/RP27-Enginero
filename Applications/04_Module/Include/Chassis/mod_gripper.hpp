/**
 * @file mod_gripper.hpp
 * @brief 独立双钩爪机构模块，复用已注册DM4340P设备，不依赖通信包结构。
 * @details 只管理钩爪，不依赖原工程的轮组、髋关节、IMU或自动爬台阶任务。
 *          所有可调数值集中在conf_gripper.hpp，此处仅定义参数与状态的含义。
 */
#ifndef MOD_GRIPPER_HPP
#define MOD_GRIPPER_HPP

#include "mtr/mtr_dm_mit.hpp"

namespace my_engineer {

/**
 * @brief 钩爪配置定义；唯一实际参数表位于01_Configuration/Include/Chassis/conf_gripper.hpp。
 * @details 数组索引0为左、1为右。角度均为电机反馈坐标的带符号角度，单位deg；
 *          MIT下发时统一转换为rad，不在不同状态中重复乘左右方向。
 */
struct SGripperConfig {
    float homeAngleDeg[2];       ///< 归位目标，电机反馈坐标，deg。
    float findSpeedRadS[2];      ///< 寻找速度，rad/s；正负值同时定义左右搜索方向。
    float findLimitDeg[2];       ///< 寻找角度边界，按绝对值判断越界，deg。
    float climbAngleDeg[2];      ///< 双侧挂住后的拉升目标，deg。
    float positionKp[2];         ///< 归位/等待/拉升的MIT位置刚度。
    float positionKd[2];         ///< 位置模式MIT阻尼。
    float positionTorqueNm[2];   ///< 位置模式MIT扭矩前馈，N·m。
    float speedKd[2];            ///< 寻找速度模式MIT阻尼，与位置模式独立。
    float hangTorqueNm[2];       ///< 挂住阈值，abs(实测扭矩)>该值时锁存该侧挂住。
    float releaseTorqueNm[2];    ///< 拉升到位后，双侧abs(扭矩)<阈值才开始归位。
    float arriveToleranceRad;    ///< 双侧实际角度的到位误差，rad。
    float smoothingAlpha;        ///< 每周期新目标权重，原式next+=(target-next)*alpha。
    float snapToleranceDeg;      ///< 平滑目标距终点小于该误差时直接吸附，deg。
    float stoppedSpeedRadS;      ///< 仅用于电机STOP/RUNNING观察状态判断，rad/s。
    uint32_t feedbackTimeoutMs;  ///< CAN反馈过期阈值，ms。
    uint32_t commandTimeoutMs;   ///< 0x03命令有效期，ms；由System消费此参数。
    uint32_t enableWaitMs;       ///< 使能后等待双侧新反馈的最长时间，ms。
    uint32_t enableRetryMs;      ///< 等待反馈期间重复使能的间隔，ms。
    uint32_t disableRetryMs;     ///< 禁用状态重复发送卸力/禁用的间隔，ms。
    uint32_t taskPeriodMs;       ///< 控制任务周期，ms；由Tasks读取，机构不自行调度。
};

class CModGripper {
public:
    enum class ECommandMode : uint8_t { NONE, WAIT, FIND_STEP };
    /** @brief 机构自己的输入契约；协议ID、包结构和有效期判断均由System处理。 */
    struct SCommand {
        bool valid = false;     ///< System已核对命令有效期，失效时必须撤销输出。
        bool enable = false;    ///< 机构总使能，false区别于WAIT的位置保持。
        bool hasMode = false;   ///< 协议保留值映射为false，不改变当前动作。
        ECommandMode mode = ECommandMode::NONE;
        uint32_t revision = 0;  ///< 命令更新序号，重复模式不会重启动作。
    };
    enum class EState : uint8_t {
        DISABLED, WAIT_FEEDBACK, HOMING, WAIT, FIND_STEP, CLIMBING, FAULT
    };
    enum class EFault : uint8_t {
        NONE, COMMAND_TIMEOUT, FEEDBACK_TIMEOUT, MOTOR_FAULT, ENABLE_TIMEOUT, CAN_TX_ERROR
    };
    /** @brief 只读运行快照；协议没有的内部状态/故障仍可在调试器中观察。 */
    struct SInfo {
        EState state = EState::DISABLED;
        EFault fault = EFault::NONE;
        bool online[2]{}, hooked[2]{};
        float angleDeg[2]{}, targetDeg[2]{}, speedRadS[2]{}, torqueNm[2]{};
        uint8_t motorStatus[2]{}; ///< DM反馈的状态/故障高4位。
        uint32_t feedbackTimestampMs[2]{}, txErrors = 0;
    };

    EAppStatus Init(CDevMtrDM_MIT &left, CDevMtrDM_MIT &right,
                    const SGripperConfig &config);
    void Prepare(uint32_t nowMs); ///< 控制任务首次运行时先撤销上次可能残留的输出。
    SInfo GetInfo() const; ///< 任务上下文取得一致快照，不在ISR中调用。

    /**
     * @brief 执行一个机构控制周期；不创建任务、不延时、不访问通信对象。
     * @param command System转换后的机构命令，包含有效标志和更新序号。
     * @param nowMs HAL毫秒时基，用于CAN反馈及动作超时。
     */
    void Update(const SCommand &command, uint32_t nowMs);
private:
    void UpdateFeedback_(uint32_t nowMs);
    void BeginEnable_(ECommandMode mode, uint32_t nowMs);
    void BeginHoming_();
    void BeginFind_();
    void Fault_(EFault fault, uint32_t nowMs);
    void Disable_(uint32_t nowMs, bool force);
    bool Enable_(uint32_t nowMs);
    bool Position_(const float targetDeg[2]);
    bool Speed_();
    bool Arrived_(const float targetDeg[2]) const;
    void ClearHooks_();
    void PublishInfo_();

    CDevMtrDM_MIT *motor_[2]{};
    bool initialized_ = false;
    SGripperConfig config_{};
    SInfo info_{};
    SInfo publishedInfo_{}; ///< 每周期结束原子发布，GetInfo不会读到状态更新到一半的数据。
    CDevMtrDM_MIT::SFeedback feedback_[2]{};
    uint32_t enableBaselineSequence_[2]{};
    uint32_t enableStartedMs_ = 0, lastEnableMs_ = 0, lastDisableMs_ = 0;
    uint32_t commandRevision_ = 0;
    float nextAngleDeg_[2]{}; ///< 平滑输出从实测角开始，避免重新使能时跳到旧目标。
    bool enabled_ = false, findAfterHoming_ = false, disableSent_ = false;
    ECommandMode previousMode_ = ECommandMode::NONE;
};

} // namespace my_engineer
#endif
