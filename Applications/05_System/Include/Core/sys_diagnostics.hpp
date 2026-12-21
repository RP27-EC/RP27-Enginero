/** @file sys_diagnostics.hpp @brief 本板错误历史计数，不占通信字段。 */
#pragma once
#include "conf_common.hpp"
namespace my_engineer {
enum class ESystemError : uint8_t {
    MASTER_OFFLINE, ///< 主板掉线次数。
    CTRL_LAUNCHER_TIMEOUT, ///< 0x00过期次数。
    CTRL_GIMBAL_TIMEOUT, ///< 0x01过期次数。
    REFEREE_TIMEOUT, ///< 0x02过期次数。
    CTRL_GRIPPER_TIMEOUT, ///< 0x03过期次数。
    UART10_ERROR, ///< USART10错误次数。
    UART7_ERROR, ///< UART7错误次数。
    UART10_OVERFLOW, ///< USART10缓存溢出次数。
    UART7_OVERFLOW, ///< UART7缓存溢出次数。
    UART10_HEADER, ///< USART10非法帧头次数。
    IMU_CRC, ///< IMU校验错误次数。
    IMU_INVALID, ///< IMU非法数值次数。
    INVALID_TARGET, ///< 非法云台目标次数。
    UART10_TX, ///< USART10发送失败次数。
    CAN1_TX, ///< CAN1发送失败次数。
    CAN2_TX, ///< CAN2发送失败次数。
    CAN3_TX, ///< CAN3发送失败次数。
    MOTOR_FRIC_L, ///< 左摩擦轮掉线次数。
    MOTOR_FRIC_R, ///< 右摩擦轮掉线次数。
    MOTOR_DIAL, ///< 拨盘掉线次数。
    MOTOR_SHOOT_YAW, ///< 发射Yaw掉线次数。
    MOTOR_SHOOT_PITCH, ///< 发射Pitch掉线次数。
    MOTOR_VISUAL_YAW, ///< 图传Yaw掉线次数。
    MOTOR_VISUAL_PITCH, ///< 图传Pitch掉线次数。
    MOTOR_GRIPPER_L, ///< 左钩爪掉线次数。
    MOTOR_GRIPPER_R, ///< 右钩爪掉线次数。
    DM_FAULT_SHOOT_YAW, ///< 发射Yaw故障次数。
    DM_FAULT_SHOOT_PITCH, ///< 发射Pitch故障次数。
    DM_FAULT_VISUAL_YAW, ///< 图传Yaw故障次数。
    DM_FAULT_GRIPPER_L, ///< 左钩爪故障次数。
    DM_FAULT_GRIPPER_R, ///< 右钩爪故障次数。
    DM_ENABLE_SHOOT_YAW, ///< 发射Yaw使能超时次数。
    DM_ENABLE_SHOOT_PITCH, ///< 发射Pitch使能超时次数。
    DM_ENABLE_VISUAL_YAW, ///< 图传Yaw使能超时次数。
    DM_ENABLE_GRIPPER_L, ///< 左钩爪使能超时次数。
    DM_ENABLE_GRIPPER_R, ///< 右钩爪使能超时次数。
    IMU_OFFLINE, ///< IMU掉线次数。
    VISUAL_HOME_FAILED, ///< 图传归位失败次数。
    KINEMATIC_INVALID, ///< 姿态映射不可解次数。
    FRIC_BLOCK_L, ///< 左轮堵转次数。
    FRIC_BLOCK_R, ///< 右轮堵转次数。
    DIAL_JAM, ///< 拨盘单发堵转次数。
    DIAL_RETRY_OK, ///< 拨盘重试成功次数。
    DIAL_RETRY_FAILED, ///< 拨盘重试失败次数。
    DIAL_HOLD_JAM, ///< 拨盘保持堵转次数。
    DIAL_HOME_FAILED, ///< 拨盘校准失败次数。
    FRICTION_PARAMETER, ///< 摩擦轮参数错次数。
    DIAL_PARAMETER, ///< 拨盘参数错次数。
    GIMBAL_PARAMETER, ///< 云台参数错次数。
    COUNT
};
/** @brief 连续设备组的枚举偏移；offset须小于该组设备数。 */
inline ESystemError ErrorAt(ESystemError first,size_t offset) {return static_cast<ESystemError>(size_t(first)+offset);}
class CSystemDiagnostics {
public:
    uint32_t count[size_t(ESystemError::COUNT)]{}; ///< 上电清零，RAM历史累计；恢复不清除，不做掉电保存。
    volatile uint8_t clearRequest=0; ///< 调试写1清历史次数；不清当前故障、动作或边沿状态。
    /** @brief 累加独立事件n次；只在任务上下文调用，临界区避免多个任务丢计数。 */
    void Add(ESystemError error,uint32_t n=1) {taskENTER_CRITICAL();count[size_t(error)]+=n;taskEXIT_CRITICAL();}
    /** @brief 持续故障只计进入沿；armed=false用于尚未取得有效数据的设备。 */
    void Observe(ESystemError error,bool fault,bool armed=true) {
        const size_t i=size_t(error);taskENTER_CRITICAL();const bool active=armed&&fault;
        if(active&&!active_[i])++count[i];
        active_[i]=active;taskEXIT_CRITICAL();
    }
    /** @brief 曾在线再掉线才计数，开局未安装设备不记掉线。 */
    void ObserveOnline(ESystemError error,bool online) {
        const size_t i=size_t(error);if(online)seenOnline_[i]=true;Observe(error,!online,seenOnline_[i]);
    }
    /** @brief RX任务消费清零请求；保留边沿状态，持续故障不会因清零立即重复计数。 */
    void ProcessClear() {if(clearRequest!=1)return;taskENTER_CRITICAL();for(auto &v:count)v=0;clearRequest=0;taskEXIT_CRITICAL();}
private:
    bool active_[size_t(ESystemError::COUNT)]{},seenOnline_[size_t(ESystemError::COUNT)]{};
};
extern CSystemDiagnostics systemDiagnostics;
} // namespace my_engineer
