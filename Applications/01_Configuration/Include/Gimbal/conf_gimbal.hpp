/**
 * @file conf_gimbal.hpp
 * @brief 双云台唯一调参入口；角度全部按最终输出轴°填写，通信仍用rad。
 * @details 四轴顺序：发射Yaw0、发射Pitch1、图传Yaw2、图传Pitch3。
 *          gimbalConfig为RAM在线参数，掉电不保存；永久默认值修改本文件后重新构建。
 */
#pragma once
#include "Configuration.hpp"
#include "Shoot/conf_shoot.hpp"
namespace my_engineer {
constexpr uint32_t GIMBAL_PERIOD_MS = 1; ///< 云台任务周期ms；PID采样1ms，每次先解析IMU再计算四轴输出。
constexpr uint32_t ATOM_UART_BAUD = 2000000; ///< UART7的ATOM数据口波特率，8N1；
constexpr size_t ATOM_DMA_BYTES = 64; ///< 一帧ATOM字节数及单次DMA接收容量；避免等待多个完整帧才交付。
constexpr float GimbalDegToRad = 0.01745329251994329577f; ///< 输出轴°转换为rad，MIT协议与旋转运算使用rad。
constexpr float GimbalRadToDeg = 57.29577951308232f; ///< rad转换为输出轴°，控制配置和观察量统一用°。
/** @brief 单轴参数类型；数值只在下方四轴配置中填写，各轴互不共用限幅或PID参数。 */
struct SGimbalAxisConfig {
    float direction; ///< 电机方向，只填1或-1；位置、速度和输出使用同一方向。
    float gearRatio; ///< 减速比；直驱填1，RM2006填36。
    float zeroMotorDeg; ///< DM电机反馈零位，单位°；RM2006使用归位得到的零点。
    float minDeg; ///< 本轴编码器机械角下限，单位°；两种控制模式均按编码器判定。
    float maxDeg; ///< 本轴编码器机械角上限，单位°；不使用IMU姿态角判断机械限位。
    float maxSpeedDegS; ///< 本轴速度上限，单位°/s。
    float maxAccelerationDegSS; ///< 本轴目标加速度上限，单位°/s²。
    float outputLimit; ///< 本轴输出限幅；DM为N·m，RM2006为C610电流原始码。
    float outputSlewPerS; ///< 本轴输出每秒变化上限；DM为N·m/s，RM2006为电流码/s；失能立即清零。
    SPidParam positionPid; ///< 本轴位置环，输出速度°/s；顺序为Kp、Ki、Kd、积分限幅、输出限幅。
    SPidParam speedPid; ///< 本轴速度环，输出扭矩或电流；顺序为Kp、Ki、Kd、积分限幅、输出限幅。
};
struct SGimbalConfig {
    // 四段分别设置对应轴的方向、减速比、限位、速度/加速度、输出变化率和PID；修改一轴不影响其它轴。
    SGimbalAxisConfig axis[4] = {
        { // axis[0] 发射Yaw DM4310
            1, ///< direction：输出轴正方向相对原始反馈的符号±1，反馈与输出同时映射。
            1, ///< gearRatio：60:60同步带，外部减速比1。
            0, ///< zeroMotorDeg：DM反馈轴机械零位°。
            -90, ///< minDeg：输出轴软限位°；此值仍待机械零位和完整行程标定，不是CAD验证的硬限位。
            90, ///< maxDeg：输出轴软限位°；此值仍待机械零位和完整行程标定。
            240, ///< maxSpeedDegS：最终输出轴目标速度上限°/s，目标平滑与控制输出共用。
            480, ///< maxAccelerationDegSS：最终输出轴目标加速度上限°/s²。
            7.0f, ///< outputLimit：最终N·m幅值上限.
            40, ///< outputSlewPerS：运行中输出变化率，N·m/s；失能和故障立即0。
            {10,1,0,40,240}, ///< positionPid：Kp/Ki/Kd/误差积分限幅/速度限幅；输出轴°→°/s。
            {0.5f,0.1,0,0.5,7.0f} ///< speedPid：Kp/Ki/Kd/误差积分限幅/输出限幅；输出轴°/s→N·m.
        },
        { // axis[1] 发射Pitch DM4340P
            1, ///< direction：输出轴正方向相对原始反馈的符号±1，反馈与输出同时映射。
            1, ///< gearRatio：76–52–76–52mm平行四边形，角度变化幅值1:1；反馈方向需单独标定。
            0, ///< zeroMotorDeg：DM反馈轴机械零位°.
            -15, ///< minDeg：输出轴软限位°；待机械零位和完整行程标定，CAD未给出此角度。
            50, ///< maxDeg：输出轴软限位°；待机械零位和完整行程标定，CAD未给出此角度。
            120, ///< maxSpeedDegS：最终输出轴目标速度上限°/s，目标平滑与控制输出共用。
            300, ///< maxAccelerationDegSS：最终输出轴目标加速度上限°/s²。
            12.0f, ///< outputLimit：最终N·m幅值上限；增大前应结合负载检查。
            60, ///< outputSlewPerS：运行中输出变化率，N·m/s；失能和故障立即0。
            {10,1,0,20,240}, ///< positionPid：Kp/Ki/Kd/误差积分限幅/速度限幅；输出轴°→°/s。
            {0.5f,0.1,0,20,12.0f} ///< speedPid：Kp/Ki/Kd/误差积分限幅/输出限幅；输出轴°/s→N·m，为待整定初值。
        },
        { // axis[2] 图传Yaw DM3510
            1, ///< direction：输出轴正方向相对原始反馈的符号±1，反馈与输出同时映射。
            1, ///< gearRatio：3510输出与Yaw转动板直联，减速比1。
            0, ///< zeroMotorDeg：DM反馈轴机械零位°
            -180, ///< minDeg：输出轴软限位°；需核对立柱、UWB和线束干涉，不能按可无限旋转使用。
            180, ///< maxDeg：输出轴软限位°；当前为待验证边界，不代表CAD确认可安全转到该点。
            200, ///< maxSpeedDegS：最终输出轴目标速度上限°/s，目标平滑与控制输出共用。
            480, ///< maxAccelerationDegSS：最终输出轴目标加速度上限°/s²。
            0.3f, ///< outputLimit：最终N·m幅值上限；增大前应结合负载检查。
            6, ///< outputSlewPerS：运行中输出变化率，N·m/s；失能和故障立即0。
            {5,1,0,30,200}, ///< positionPid：Kp/Ki/Kd/误差积分限幅/速度限幅；输出轴°→°/s。
            {0.008f,0,0,20,0.3f} ///< speedPid：Kp/Ki/Kd/误差积分限幅/输出限幅；输出轴°/s→N·m，为待整定初值。
        },
        { // axis[3] 图传Pitch RM2006
            1, ///< direction：输出轴正方向相对原始反馈的符号±1，反馈与输出同时映射。
            36, ///< gearRatio：RM2006内部减速比36；CAD为D型联轴器外部直联，无额外减速。
            0, ///< zeroMotorDeg：DM反馈轴机械零位°；2006通过顶限位计算零点，不使用此字段。
            -90, ///< minDeg：输出轴软限位°；此值仍待机械零位和完整行程标定，不是CAD验证的硬限位。初始装配范围，按实际行程调节。
            90, ///< maxDeg：输出轴软限位°；此值仍待机械零位和完整行程标定。归位正硬限位定义+90°；此运行上限可单独向内收紧以留余量。
            120, ///< maxSpeedDegS：最终输出轴目标速度上限°/s，目标平滑与控制输出共用。
            240, ///< maxAccelerationDegSS：最终输出轴目标加速度上限°/s²。
            3000, ///< outputLimit：最终电流原始码幅值上限；增大前应结合负载检查。
            80000, ///< outputSlewPerS：运行中输出变化率，电流原始码/s；失能和故障立即0。
            {4,0,0,20,120}, ///< positionPid：Kp/Ki/Kd/误差积分限幅/速度限幅；输出轴°→°/s。
            {15,0,0,100,3000} ///< speedPid：Kp/Ki/Kd/误差积分限幅/输出限幅；输出轴°/s→电流原始码，为待整定初值。
        }
    };
    // IMU原始轴编号：1=X、2=Y、3=Z，负号表示反向；三个绝对值须各不相同，且组成右手坐标系。
    // 依次填写安装基准的X/Y/Z各取哪个原始轴，例如{2,-1,3}表示X取原始Y、Y取原始-X、Z取原始Z。
    int32_t imuAxisMap[3] = {-1,2,-3}; ///< IMU轴映射；姿态四元数与角速度同步转换，在线修改按几何变化边沿接管。
    float imuMountDeg[3] = {0,0,0}; ///< 轴映射之后的安装修正Yaw/Pitch/Roll°；0表示映射后的安装基准与云台坐标一致。
    float imuZeroDeg[3] = {0,0,0}; ///< 用户设定的姿态零位Yaw/Pitch/Roll°；不随使能、模式或重连自动重置。
    float visualBaseDeg[3] = {0,0,0}; ///< 图传基座相对公共基座的安装Yaw/Pitch/Roll°，用于IMU跟随时坐标换算。
    uint32_t startupQuietMs = 6000; ///< 上电静止等待ms；此期间云台不主动运动，等待外部姿态初始化；无IMU也只等一次。
    uint32_t motorTimeoutMs = 100; ///< 单轴真实CAN反馈有效期ms；未收首帧直接离线。
    uint32_t imuTimeoutMs = 10; ///< 最新不同源时间戳IMU帧的本地年龄上限ms；重复时间戳不续期。
    uint32_t imuRecoveryMs = 50; ///< 连续有效IMU反馈恢复确认ms；避免收到一帧就恢复跟随；中断后重新计时。
    uint32_t enableRetryMs = 20; ///< DM等待使能确认时的FC使能帧重发间隔ms；每次先发零MIT。
    uint32_t enableWaitMs = 500; ///< 单次DM使能尝试等待新反馈确认上限ms；到期停该组，重新使能或反馈恢复边沿后再试。
    uint32_t disableRetryMs = 20; ///< DM失能FD帧重发间隔ms；第一次撤销许可立即发零MIT与FD。
    float homeSeekSpeedDegS = 30.0f; ///< 2006寻找限位的最终输出轴速度°/s，正值；寻位方向固定为正方向。
    float homeCurrentLimit = 1500.0f; ///< 2006寻位/回退电流幅值上限，C610原始码；同时受axis[3].outputLimit限制。
    float homeStallCurrent = 400.0f; ///< 顶紧判据的反馈电流幅值门槛，C610原始码；不使用扭矩单位。
    float homeStallSpeedDegS = 2.0f; ///< 顶紧低速门槛，最终输出轴°/s；须与大电流同时持续成立。
    uint32_t homeConfirmMs = 200; ///< 顶紧低速且大电流连续确认ms，条件消失立即清计时。
    uint32_t homeSeekTimeoutMs = 20000; ///< 正向寻找限位最长ms；到期故障卸力，不自动重复归位。
    float homeMaxTravelDeg = 200.0f; ///< 正向寻位允许的最大输出轴累计位移°；超出后故障卸力。
    float homeBackoffDeg = 90.0f; ///< 顶到限位后最终输出轴回退角°；直接填90，限位点定义+90°、回退终点定义0°。
    float homeArrivedDeg = 0.5f; ///< 归位回退到0°的输出轴实际位置容差°；只判断到位，不重写零点。
    float homeArrivedSpeedDegS = 2.0f; ///< 回退到位时实际输出轴速度门槛°/s。
    uint32_t homeArrivedStableMs = 30; ///< 回退位置和速度同时达标的连续确认ms。
    uint32_t homeBackoffTimeoutMs = 10000; ///< 回退动作最长ms；默认90°、60°/s时留有到位余量。
    float minKinematicDeterminant = 0.05f; ///< 姿态速度到机械轴速度映射的最小行列式绝对值；低于门槛停止发射侧，避免奇异放大。
    float syncErrorDeg = 5.0f; ///< 图传IMU跟随时估算姿态与发射姿态的角度差门槛°；用于本地同步异常标志。
    uint32_t syncConfirmMs = 200; ///< 同步误差持续超门槛ms后置异常；不因该观察标志关闭另一套机构。
};
extern volatile SGimbalConfig gimbalConfig; ///< 在线参数对象；几何/零位修改会触发平滑重接管，2006传动或方向改变须重新归位。
class CModGimbal;
class CDevAtomImu;
extern CModGimbal gimbalModule;
extern CDevAtomImu atomImu;
/** @brief 校验四轴、几何和归位参数；不修改配置，返回true表示数值及单位关系可用于计算。 */
bool ValidGimbalConfig(const SGimbalConfig &p);
/** @brief 绑定已注册四轴和UART7设备并启动CAN2；调度器启动后才启动IMU DMA，不在此产生运动电流。 */
EAppStatus InitGimbal();
} // namespace my_engineer
