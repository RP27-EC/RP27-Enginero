/**
 * @file conf_gripper.cpp
 * @brief 钩爪唯一参数表与设备绑定；任务统一由InitProcess创建。
 * @details 左右索引0/1；下列目标采用电机反馈坐标，角度deg、速度rad/s、扭矩N·m。
 *          CAN接口、控制/反馈ID、PMAX/VMAX/TMAX仍在conf_device.cpp注册，不在此重复。
 *          机械阈值从参考工程移植，需按实际钩爪零位和负载调节；不执行永久置零。
 */
#include "Chassis/conf_gripper.hpp"
#include "conf_device.hpp"
#include "inf_can.hpp"

namespace my_engineer {

const SGripperConfig gripperConfig = [] {
    SGripperConfig p{};
    // 归位与拉升：左右均使用带符号物理角，模块内不再乘方向，避免右侧反号两次。
    p.homeAngleDeg[0] = 0.0f; ///< 左钩爪归位角，deg；采用电机反馈坐标，不保存电机零点。
    p.homeAngleDeg[1] = 0.0f; ///< 右钩爪归位角，deg；采用电机反馈坐标，不再额外反号。
    p.climbAngleDeg[0] = 165.0f; ///< 左钩爪拉升终点，deg；双侧挂住后平滑趋近此角度。
    p.climbAngleDeg[1] = -164.0f; ///< 右钩爪拉升终点，deg；负值直接表示电机反馈坐标的负方向。

    // 寻找台阶：正负号确定旋转方向；任一侧到角度边界且尚未双侧挂住就归位。
    p.findSpeedRadS[0] = 2.0f; ///< 左钩爪寻找速度，rad/s；正号表示向反馈角增大方向旋转。
    p.findSpeedRadS[1] = -2.0f; ///< 右钩爪寻找速度，rad/s；负号表示向反馈角减小方向旋转。
    p.findLimitDeg[0] = 127.0f; ///< 左侧寻找边界，deg；未双侧挂住且abs(实测角)>=abs(该值)时归位。
    p.findLimitDeg[1] = -114.0f; ///< 右侧寻找边界，deg；按绝对值比较，达到边界时停止寻找并归位。

    // MIT位置模式：用于初始化、WAIT保持以及CLIMBING拉升。
    p.positionKp[0] = 60.0f; ///< 左侧位置MIT刚度，N·m/rad；用于归位、WAIT保持及拉升，协议范围0~500。
    p.positionKp[1] = 60.0f; ///< 右侧位置MIT刚度，N·m/rad；用于归位、WAIT保持及拉升，协议范围0~500。
    p.positionKd[0] = 2.0f; ///< 左侧位置MIT阻尼，N·m·s/rad；抑制位置模式速度变化，协议范围0~5。
    p.positionKd[1] = 2.0f; ///< 右侧位置MIT阻尼，N·m·s/rad；与寻找速度模式Kd独立，协议范围0~5。
    p.positionTorqueNm[0] = 0.0f; ///< 左侧位置模式扭矩前馈，N·m；正负沿电机反馈坐标，0表示不加前馈。
    p.positionTorqueNm[1] = 0.0f; ///< 右侧位置模式扭矩前馈，N·m；正负沿电机反馈坐标，0表示不加前馈。
    // 寻找采用kp=0的MIT速度模式，阻尼独立设置，修正参考工程未使用sp_kd的问题。
    p.speedKd[0] = 4.0f; ///< 左侧寻找速度模式阻尼，N·m·s/rad；此时Kp=0，配置范围(0,5]。
    p.speedKd[1] = 4.0f; ///< 右侧寻找速度模式阻尼，N·m·s/rad；此时Kp=0，配置范围(0,5]。

    // 挂住逐侧锁存，须双侧均成立才拉升；拉升到位且双侧卸载后自动回到归位流程。
    p.hangTorqueNm[0] = 2.0f; ///< 左侧挂住阈值，N·m；abs(实测扭矩)>该值就锁存本轮左侧挂住标志。
    p.hangTorqueNm[1] = 2.0f; ///< 右侧挂住阈值，N·m；左右挂住标志都成立后才进入拉升。
    p.releaseTorqueNm[0] = 1.0f; ///< 左侧卸载阈值，N·m；双侧到位且两侧abs(扭矩)各自<阈值后归位。
    p.releaseTorqueNm[1] = 1.0f; ///< 右侧卸载阈值，N·m；与左侧条件同时满足，不能仅凭单侧卸载归位。
    p.arriveToleranceRad = 0.05f; ///< 双侧实际角的到位容差，rad，约2.86deg；用于归位与拉升结束判断，取严格小于。

    // 一阶平滑；该系数按下方1ms周期使用。
    p.smoothingAlpha = 0.01f; ///< 每1ms周期的目标新值权重，无单位，范围(0,1]；越大目标趋近越快。
    p.snapToleranceDeg = 0.04f; ///< 平滑目标的吸附误差，deg；距终点小于该值就直接赋终点，不是实际角到位容差。
    p.stoppedSpeedRadS = 0.1f; ///< 静止观察阈值，rad/s；abs(速度)<该值标记STOP，仅影响观察状态，不切换动作。

    // 所有时间阈值单位ms。0x03有效期也传给系统层，避免两处超时配置不一致。
    p.feedbackTimeoutMs = 50; ///< 单台CAN反馈有效期，ms；运行中任一侧反馈年龄>=该值则双侧禁用并锁存故障。
    p.commandTimeoutMs = 50; ///< 串口0x03命令有效期，ms；板间通信系统与钩爪系统共用此值，超时禁用双侧。
    p.enableWaitMs = 500; ///< 首次/重新使能后的双侧新反馈等待上限，ms；到期仍未齐则禁用并锁存故障。
    p.enableRetryMs = 20; ///< 等待反馈期间的使能重发间隔，ms；每次同时发送全零MIT，不下发运动目标。
    p.disableRetryMs = 20; ///< 禁用/故障状态的卸力与禁用帧重发间隔，ms；首次停机立即发送，不等待此间隔。
    p.taskPeriodMs = 1; ///< 钩爪控制任务周期，ms；1ms对应1000Hz调度，修改时需同步考虑平滑权重。
    return p;
}();

CModGripper gripperModule;

EAppStatus InitGripper() {
    // 直接绑定已有对象，不另行注册电机、不改两台电机的CAN/ID和MIT量程。
    if (gripperModule.Init(gripperMotor_L, gripperMotor_R, gripperConfig) != APP_OK)
        return APP_ERROR;
    const auto canID = gripperMotor_L.GetCanInterfaceID();
    if (canID != gripperMotor_R.GetCanInterfaceID()) return APP_ERROR;
    const auto found = InterfaceIDMap.find(canID);
    if (found == InterfaceIDMap.end() || found->second->interfaceType != CInfBase::EInfType::INF_CAN)
        return APP_ERROR;
    // 两台钩爪当前绑定CAN3，只启动该接口；其余已注册电机不会被使能。
    if (found->second->interfaceStatus != APP_BUSY && found->second->StartTransfer() != APP_OK)
        return APP_ERROR;
    return APP_OK;
}
} // namespace my_engineer
