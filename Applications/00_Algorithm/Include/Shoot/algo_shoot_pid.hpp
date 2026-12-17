// 位置式与增量式 PID 接口。

#ifndef __PID_H
#define __PID_H

// PID 控制器状态与参数。所有量使用同一物理单位体系。
typedef struct
{
    float Kp; // 比例系数，输出单位/误差单位。
    float Ki; // 积分系数，输出单位/(误差单位·s)。
    float Kd; // 微分系数，输出单位·s/误差单位。
    float IntegralLimit; // 误差积分绝对限幅，误差单位·s。
    float OutputLimit; // 控制输出绝对限幅
    float Output; // 本次控制输出
    float SetPoint; // 目标值
    float Error; // 当前误差：目标值 - 测量值
    float LastError; // 上一次误差
    float PreviousError; // 上上次误差，供增量式 PID 使用
    float Integral; // 误差积分值
    float ControlTime; // 固定控制周期，单位：s
    float ConfigKp; // 最近一次同步的配置值。
    float ConfigKi; ///< 最近一次同步的积分系数，用于检测在线参数变化。
    float ConfigKd; ///< 最近一次同步的微分系数，用于检测在线参数变化。
    float ConfigIntegralLimit; ///< 最近一次同步的误差积分限幅。
    float ConfigOutputLimit; ///< 最近一次同步的输出限幅。
    float ConfigControlTime; ///< 最近一次同步的固定控制周期，s。
} PID_Controller_t;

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
              float integral_limit, float output_limit, float control_time);
// 仅配置值变化时同步；直接修改 PID 成员不会被周期覆盖。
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
                          float control_time);
/**
 * @brief 执行一次位置式PID计算。
 * @details 以目标减测量值求误差，按ControlTime计算误差微分，再调用带抗积分饱和的控制计算。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 * @param setpoint PID目标值，与当前测量量使用相同单位。
 * @param current_value PID当前测量值，与目标值使用相同单位。
 * @return 当前限幅输出；控制器为空时返回0。
 */
float PID_Calc(PID_Controller_t *pid, float setpoint, float current_value);
// 外部微分输入，保留积分抗饱和和输出限幅；feedforward为叠加输出。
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
                             float derivative, float feedforward = 0.0f);
/**
 * @brief 执行一次增量式PID计算。
 * @details 根据本次及前两次误差计算输出增量，累加到上次输出后限幅；不能与位置式计算共用同一个运行实例。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 * @param setpoint PID目标值，与当前测量量使用相同单位。
 * @param current_value PID当前测量值，与目标值使用相同单位。
 * @return 累加并限幅后的控制输出；控制器为空时返回0。
 */
float PID_Calc_Incremental(PID_Controller_t *pid, float setpoint, float current_value);
/**
 * @brief 清零PID运行状态。
 * @details 清除当前输出、目标、误差历史和积分；保留增益、限幅及采样周期，供停机或动作切换时重新起算。
 * @param pid 当前独立PID实例，保存该控制环的积分、误差与参数。
 */
void PID_Reset(PID_Controller_t *pid);


// 共用算法入口；各控制器实例保存自己的参数和运行状态。
typedef struct
{
    void (*init)(
        // pid：当前独立PID实例，保存该控制环的积分、误差与参数。
        // kp：比例系数，输出单位/误差单位。
        // ki：积分系数，输出单位/(误差单位·s)。
        // kd：微分系数，输出单位·s/误差单位。
        // integral_limit：误差积分绝对限幅，误差单位·s。
        // output_limit：PID输出绝对限幅，单位与该环输出一致。
        PID_Controller_t *pid, float kp, float ki, float kd, float integral_limit, float output_limit,
        float control_time); // 初始化模块。
    void (*update_parameters)(
        // pid：当前独立PID实例，保存该控制环的积分、误差与参数。
        // kp：比例系数，输出单位/误差单位。
        // ki：积分系数，输出单位/(误差单位·s)。
        // kd：微分系数，输出单位·s/误差单位。
        // integral_limit：误差积分绝对限幅，误差单位·s。
        // output_limit：PID输出绝对限幅，单位与该环输出一致。
        PID_Controller_t *pid, float kp, float ki, float kd, float integral_limit, float output_limit,
        float control_time); // 同步变化后的 PID 参数。
    float (*calc)(PID_Controller_t *pid, float setpoint, float current_value); // 计算位置式 PID 输出。
    float (*calc_incremental)(PID_Controller_t *pid, float setpoint, float current_value); // 计算增量式 PID 输出。
    void (*reset)(PID_Controller_t *pid); // 清空 PID 积分和误差状态。
} PidAlgorithmOps;

typedef struct
{
    PidAlgorithmOps ops; // 固定操作接口，随程序保存。
} PidAlgorithm;

extern const PidAlgorithm pid_algorithm; // 模块统一访问入口。

#endif // __PID_H
