/** @file mod_gimbal.hpp @brief 双云台控制与归位；输入为物理快照，输出为扭矩/电流，不依赖串口或设备发送。 */
#pragma once
#include "Gimbal/conf_gimbal.hpp"
namespace my_engineer {
class CModGimbal {
public:
    enum class EHome : uint8_t { UNHOMED, SEEK, BACKOFF, READY, FAULT };
    enum class EVisualSource : uint8_t { MECHANICAL_TARGET, IMU_FOLLOW };
    enum class EReason : uint8_t { NONE, DISABLED, COMMAND, OFFLINE, DRIVE, IMU, HOME, PARAMETER, QUIET, CAN, KINEMATIC };
    struct SInput {
        bool valid=false,enable=false,gyroMode=false;
        float targetDeg[2]{}; ///< 主板共享目标的yaw/pitch°，已从rad转换。
        uint32_t commandEpoch=0; ///< 接收端逐包识别的模式/使能跳变代数；同批多次切换也触发重新接管。
        bool online[4]{},driveReady[4]{},fault[4]{};
        float motorAngleDeg[3]{},motorSpeedDegS[4]{}; ///< 前三轴原始电机角度°，四轴原始电机角速度°/s。
        int64_t pitchEncoder=0;
        int16_t pitchCurrent=0;
        uint32_t pitchTimestampMs=0,pitchSequence=0;
        bool imuValid=false;
        float quaternion[4]={1,0,0,0},gyroRadS[3]{};
    };
    struct SInfo {
        EHome home=EHome::UNHOMED;
        EVisualSource visualSource=EVisualSource::MECHANICAL_TARGET;
        EReason shootReason=EReason::DISABLED,visualReason=EReason::DISABLED;
        bool shootActive=false,visualActive=false,shootGyroMode=false,imuReady=false;
        bool online[4]{},homed=false,targetClamped[4]{},syncFault=false;
        float angleDeg[4]{},speedDegS[4]{},targetDeg[4]{},plannedDeg[4]{},plannedSpeedDegS[4]{},output[4]{};
        float imuAngleDeg[2]{},imuRateDegS[2]{},visualEstimatedDeg[2]{},syncErrorDeg[2]{};
        double pitchZeroCounts=0;
        uint32_t transitions=0,sourceTransitions=0,homeStarts=0,homeFailures=0;
    } info;
    volatile uint8_t homeRequest=0; ///< 写1请求2006重新归位，必须同时具有有效使能；处理后回0，不占协议保留位。
    /** @brief 执行一个1ms机构周期；读取配置快照、检测边沿、推进归位/四轴闭环并更新输出，不发送CAN。 */
    void Update(const SInput &input,const SGimbalConfig &config,uint32_t nowMs);
private:
    struct SAxisState {PID_Controller_t position{},speed{};float reference=0,velocity=0,output=0;};
    SAxisState axis_[4]{};
    bool previousShoot_=false,previousVisual_=false,previousMode_=false,previousEnable_=false;
    bool previousImu_=false,homeTiming_=false,arriveTiming_=false,syncTiming_=false;
    bool geometrySeen_=false,pitchSeen_=false,startupDone_=false;
    uint32_t epoch_=0,stateMs_=0,homeSince_=0,arriveSince_=0,syncSince_=0,pitchTick_=0,pitchSeq_=0,lastMs_=0;
    int64_t seekStart_=0;
    SGimbalConfig geometry_{};
    /** @brief 清两个PID并用当前实际位置/速度建立内部目标，模式或有效性边沿只调用一次。 */
    void Capture(size_t i,float angle,float speed);
    /** @brief 清轴运行状态并立即置0输出；持续失能只维持0，不反复清积分。 */
    void StopAxis(size_t i);
    /** @brief 限速限加速度推进内部角度目标，位置与速度环生成最终输出并限制输出变化率。 */
    float Control(size_t i,float target,float angle,float speed,const SGimbalAxisConfig &p,float dt,bool mechanicalLimit);
    /** @brief 仅推进角度参考和位置PID，返回该坐标系的角速度目标；不更新速度环或输出。 */
    float PlanSpeed(size_t i,float target,float angle,float speed,const SGimbalAxisConfig &p,float dt,bool mechanicalLimit);
    /** @brief 按输出轴角速度目标计算速度PID与输出变化率，始终执行真实机械角限位。 */
    float SpeedOutput(size_t i,float requested,float speed,const SGimbalAxisConfig &p,float dt);
    /** @brief 将2006归位故障锁存并撤销图传输出；只能通过新的总使能边沿或显式归位请求重试。 */
    void FailHome();
    /** @brief 按正向寻位、顶紧确认、回退到0推进归位；所有距离使用最终输出轴°。 */
    void UpdateHome(const SInput &,const SGimbalConfig &,uint32_t now,float dt);
};
} // namespace my_engineer
