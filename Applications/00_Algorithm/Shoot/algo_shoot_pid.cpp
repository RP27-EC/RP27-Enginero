// 位置式与增量式 PID 不能共用同一个实例。

#include "Shoot/algo_shoot_pid.hpp"

// 双向限幅。
/**
 * @brief 将控制量限制在对称范围内。
 * @details value与limit使用相同单位，返回值保持在[-limit, limit]；用于积分状态和控制输出限幅。
 * @param value 参与限幅、校验或编码换算的输入值。
 * @param limit 当前函数允许的绝对上限，物理单位与被限制量一致。
 * @return 限幅后的控制量。
 */
static float PID_Clamp(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

// 浮点绝对值。
/**
 * @brief 计算浮点量的绝对值。
 * @details 用于将PID积分与输出限幅统一为非负幅值，不改变其它控制器状态。
 * @param value 参与限幅、校验或编码换算的输入值。
 * @return 输入值的绝对值。
 */
static float PID_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

// 初始化参数并清空状态；control_time 单位为秒。
/**
 * @brief 初始化一个独立PID控制器。
 * @details 写入增益、限幅和采样周期，并清零积分及历史误差；周期以秒为单位，非正周期按1ms处理。空指针直接返回。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 * @param kp 比例系数，输出单位/误差单位。
 * @param ki 积分系数，输出单位/(误差单位·s)。
 * @param kd 微分系数，输出单位·s/误差单位。
 * @param integral_limit 误差积分绝对限幅，误差单位·s。
 * @param output_limit PID输出绝对限幅，单位与该环输出一致。
 * @param control_time 固定PID计算周期，s。
 */
void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit, float control_time)
{
    if (pid == 0)
    {
        return;
    }

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->IntegralLimit = PID_Abs(integral_limit);
    pid->OutputLimit = PID_Abs(output_limit);
    pid->ControlTime = (control_time > 0.0f) ? control_time : 0.001f;
    pid->ConfigKp = kp;
    pid->ConfigKi = ki;
    pid->ConfigKd = kd;
    pid->ConfigIntegralLimit = integral_limit;
    pid->ConfigOutputLimit = output_limit;
    pid->ConfigControlTime = control_time;

    PID_Reset(pid);
}

/**
 * @brief 同步在线修改的PID参数。
 * @details 仅在配置发生变化时写入新参数；保留历史误差和积分，并按新限幅约束已有积分及输出。空指针直接返回。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 * @param kp 比例系数，输出单位/误差单位。
 * @param ki 积分系数，输出单位/(误差单位·s)。
 * @param kd 微分系数，输出单位·s/误差单位。
 * @param integral_limit 误差积分绝对限幅，误差单位·s。
 * @param output_limit PID输出绝对限幅，单位与该环输出一致。
 * @param control_time 固定PID计算周期，s。
 */
void PID_UpdateParameters(PID_Controller_t *pid, float kp, float ki, float kd,
                          float integral_limit, float output_limit,
                          float control_time)
{
    if (pid == 0) { return; }
    if (pid->ConfigKp == kp && pid->ConfigKi == ki &&
        pid->ConfigKd == kd &&
        pid->ConfigIntegralLimit == integral_limit &&
        pid->ConfigOutputLimit == output_limit &&
        pid->ConfigControlTime == control_time)
    { return; }
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->IntegralLimit = PID_Abs(integral_limit);
    pid->OutputLimit = PID_Abs(output_limit);
    if (control_time > 0.0f) { pid->ControlTime = control_time; }
    pid->Integral = PID_Clamp(pid->Integral, pid->IntegralLimit);
    pid->Output = PID_Clamp(pid->Output, pid->OutputLimit);
    pid->ConfigKp = kp;
    pid->ConfigKi = ki;
    pid->ConfigKd = kd;
    pid->ConfigIntegralLimit = integral_limit;
    pid->ConfigOutputLimit = output_limit;
    pid->ConfigControlTime = control_time;
}

// 位置式 PID，带积分和输出限幅。
/**
 * @brief 执行一次位置式PID计算。
 * @details 以目标减测量值求误差，按ControlTime计算误差微分，再调用带抗积分饱和的控制计算。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 * @param setpoint PID目标值，与当前测量量使用相同单位。
 * @param current_value PID当前测量值，与目标值使用相同单位。
 * @return 当前限幅输出；控制器为空时返回0。
 */
float PID_Calc(PID_Controller_t *pid, float setpoint, float current_value)
{
    if (pid == 0) return 0.0f;
    const float error = setpoint - current_value;
    const float derivative = (error - pid->LastError) / pid->ControlTime;
    return PID_CalcWithDerivative(pid, setpoint, error, derivative);
}

/**
 * @brief 使用外部给定的误差微分和前馈执行PID计算。
 * @details 先计算候选积分；若输出饱和且误差会加重饱和，则保持原积分。最后叠加比例、积分、微分及前馈并更新历史状态。
 * @return 当前限幅输出；控制器为空时返回0。
 * @param pid 当前独立PID实例，空指针直接返回0。
 * @param setpoint 用于记录的目标值，与误差使用同一物理量单位。
 * @param error 调用者已计算的目标减测量误差。
 * @param derivative 外部计算的误差变化率，误差单位/s。
 * @param feedforward 叠加到PID的前馈量，单位与PID输出相同。
 */
float PID_CalcWithDerivative(PID_Controller_t *pid, float setpoint, float error,
                             float derivative, float feedforward)
{
    if (pid == 0) return 0.0f;
    pid->SetPoint = setpoint;
    pid->Error = error;

    // 先计算候选积分值；输出已饱和且误差仍会加剧饱和时，不再积分。
    const float candidate_integral = PID_Clamp(pid->Integral + error * pid->ControlTime,
                                               pid->IntegralLimit);
    const float proportional = pid->Kp * error;
    const float differential = pid->Kd * derivative;
    float raw_output = proportional + pid->Ki * candidate_integral + differential + feedforward;

    if (((raw_output > pid->OutputLimit) && (pid->Error > 0.0f)) ||
        ((raw_output < -pid->OutputLimit) && (pid->Error < 0.0f)))
    {
        raw_output = proportional + pid->Ki * pid->Integral + differential + feedforward;
    }
    else
    {
        pid->Integral = candidate_integral;
    }

    pid->Output = PID_Clamp(raw_output, pid->OutputLimit);
    pid->PreviousError = pid->LastError;
    pid->LastError = pid->Error;

    return pid->Output;
}

// 增量式 PID，返回累加后的限幅输出。
/**
 * @brief 执行一次增量式PID计算。
 * @details 根据本次及前两次误差计算输出增量，累加到上次输出后限幅；不能与位置式计算共用同一个运行实例。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 * @param setpoint PID目标值，与当前测量量使用相同单位。
 * @param current_value PID当前测量值，与目标值使用相同单位。
 * @return 累加并限幅后的控制输出；控制器为空时返回0。
 */
float PID_Calc_Incremental(PID_Controller_t *pid, float setpoint, float current_value)
{
    float delta_output; // 增量式PID本周期的输出增量。

    if (pid == 0)
    {
        return 0.0f;
    }

    pid->SetPoint = setpoint;
    pid->Error = setpoint - current_value;

    delta_output = pid->Kp * (pid->Error - pid->LastError)
                 + pid->Ki * pid->Error * pid->ControlTime
                 + pid->Kd * (pid->Error - 2.0f * pid->LastError + pid->PreviousError)
                   / pid->ControlTime;

    pid->Output = PID_Clamp(pid->Output + delta_output, pid->OutputLimit);
    pid->PreviousError = pid->LastError;
    pid->LastError = pid->Error;

    return pid->Output;
}

// 清空控制状态，保留参数。
/**
 * @brief 清零PID运行状态。
 * @details 清除当前输出、目标、误差历史和积分；保留增益、限幅及采样周期，供停机或动作切换时重新起算。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 */
void PID_Reset(PID_Controller_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->Output = 0.0f;
    pid->SetPoint = 0.0f;
    pid->Error = 0.0f;
    pid->LastError = 0.0f;
    pid->PreviousError = 0.0f;
    pid->Integral = 0.0f;
}

// 绑定现有状态与函数，供外部通过模块结构体访问。
const PidAlgorithm pid_algorithm = // 位置式/增量式PID及参数同步函数的统一只读操作入口。
{
    .ops = {
        .init = PID_Init,
        .update_parameters = PID_UpdateParameters,
        .calc = PID_Calc,
        .calc_incremental = PID_Calc_Incremental,
        .reset = PID_Reset,
    }
};
