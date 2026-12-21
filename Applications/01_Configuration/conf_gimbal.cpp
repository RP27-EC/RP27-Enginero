/** @file conf_gimbal.cpp @brief 双云台参数验证、对象实例和已有设备接口绑定。 */
#include "Gimbal/conf_gimbal.hpp"
#include "Gimbal/mod_gimbal.hpp"
#include "imu/dev_atom_imu.hpp"
#include "conf_device.hpp"
#include "usart.h"
namespace my_engineer {
volatile SGimbalConfig gimbalConfig{};
CModGimbal gimbalModule;
CDevAtomImu atomImu;
namespace {
/** @brief 验证非负有限值；用于允许关闭的PID增益及积分限幅。 */
bool Nonnegative(float x){return std::isfinite(x)&&x>=0;}
/** @brief 验证有限正数；用于速度、传动比和输出限幅。 */
bool Positive(float x){return std::isfinite(x)&&x>0;}
/** @brief 验证毫秒持续时间处于uint32回绕比较的有效半周期内。 */
bool Time(uint32_t x){return x>0&&x<0x80000000U;}
/** @brief 检查PID增益和限幅数值；不代表已完成实际负载闭环整定。 */
bool Pid(const SPidParam &p){return Nonnegative(p.kp)&&Nonnegative(p.ki)&&Nonnegative(p.kd)&&Nonnegative(p.integralLimit)&&Positive(p.outputLimit);}
}
/** @brief 检查四轴、安装几何、时效与归位参数；仅返回有效性，不修改在线配置或输出。 */
bool ValidGimbalConfig(const SGimbalConfig &p) {
    for(size_t i=0;i<4;++i) {
        const auto &a=p.axis[i];
        if(std::fabs(a.direction)!=1||!Positive(a.gearRatio)||!std::isfinite(a.zeroMotorDeg)||std::fabs(a.zeroMotorDeg)>1000000||!std::isfinite(a.minDeg)||!std::isfinite(a.maxDeg)||a.minDeg>=a.maxDeg||
           !Positive(a.maxSpeedDegS)||!Positive(a.maxAccelerationDegSS)||!Positive(a.outputLimit)||!Positive(a.outputSlewPerS)||!Pid(a.positionPid)||!Pid(a.speedPid))return false;
    }
    // 有符号轴置换必须是右手旋转，不能用镜像矩阵转换姿态四元数。
    int axisIndex[3], signProduct=1;
    for(size_t i=0;i<3;++i) {
        const int v=p.imuAxisMap[i];
        if(v==0||v < -3||v>3)return false;
        axisIndex[i]=std::abs(v)-1;signProduct*=v>0?1:-1;
        for(size_t j=0;j<i;++j)if(axisIndex[i]==axisIndex[j])return false;
    }
    int parity=1;
    for(size_t i=0;i<3;++i)for(size_t j=i+1;j<3;++j)if(axisIndex[i]>axisIndex[j])parity=-parity;
    if(signProduct*parity!=1)return false;
    if(p.axis[0].outputLimit>10||p.axis[1].outputLimit>28||p.axis[2].outputLimit>1||p.axis[3].outputLimit>10000)return false;
    for(size_t i=0;i<3;++i)if(!std::isfinite(p.imuMountDeg[i])||!std::isfinite(p.imuZeroDeg[i])||!std::isfinite(p.visualBaseDeg[i]))return false;
    // 归位顶紧点由homeBackoffDeg定义；正常软限位可收在硬限位内，只要求归位终点0°位于运行范围。
    return p.startupQuietMs<0x80000000U&&Time(p.motorTimeoutMs)&&Time(p.imuTimeoutMs)&&Time(p.imuRecoveryMs)&&Time(p.enableRetryMs)&&Time(p.enableWaitMs)&&
        Time(p.disableRetryMs)&&Positive(p.homeSeekSpeedDegS)&&p.homeSeekSpeedDegS<=p.axis[3].maxSpeedDegS&&Positive(p.homeCurrentLimit)&&p.homeCurrentLimit<=p.axis[3].outputLimit&&
        Positive(p.homeStallCurrent)&&p.homeStallCurrent<=p.homeCurrentLimit&&Positive(p.homeStallSpeedDegS)&&Time(p.homeConfirmMs)&&Time(p.homeSeekTimeoutMs)&&
        Positive(p.homeMaxTravelDeg)&&Positive(p.homeBackoffDeg)&&p.axis[3].minDeg<=0&&p.axis[3].maxDeg>=0&&
        Positive(p.homeArrivedDeg)&&p.homeArrivedDeg<p.homeBackoffDeg&&Positive(p.homeArrivedSpeedDegS)&&Time(p.homeArrivedStableMs)&&Time(p.homeBackoffTimeoutMs)&&Positive(p.syncErrorDeg)&&Time(p.syncConfirmMs)&&Positive(p.minKinematicDeterminant)&&p.minKinematicDeterminant<=1;
}
/** @brief 核对四轴CAN2绑定和UART7真实2M波特率，初始化ATOM设备并启动CAN2，DMA由任务启动。 */
EAppStatus InitGimbal() {
    if(huart7.Instance!=UART7||huart7.Init.BaudRate!=ATOM_UART_BAUD)return APP_ERROR;
    if(!ValidGimbalConfig(ReadTuning(gimbalConfig)))return APP_ERROR;
    const auto can=InterfaceIDMap.find(EInterfaceID::INF_CAN2),uart=InterfaceIDMap.find(EInterfaceID::INF_UART7);
    if(can==InterfaceIDMap.end()||uart==InterfaceIDMap.end()||can->second->interfaceType!=CInfBase::EInfType::INF_CAN||uart->second->interfaceType!=CInfBase::EInfType::INF_UART)return APP_ERROR;
    if(gimbalMotor_Shootlyaw.GetCanInterfaceID()!=EInterfaceID::INF_CAN2||gimbalMotor_Shootlpitch.GetCanInterfaceID()!=EInterfaceID::INF_CAN2||
       gimbalMotor_Visualyaw.GetCanInterfaceID()!=EInterfaceID::INF_CAN2||gimbalMotor_Visualpitch.GetCanInterfaceID()!=EInterfaceID::INF_CAN2)return APP_ERROR;
    if(atomImu.Bind(*static_cast<CInfUART*>(uart->second))!=APP_OK)return APP_ERROR;
    if(can->second->interfaceStatus!=APP_BUSY&&can->second->StartTransfer()!=APP_OK)return APP_ERROR;
    return APP_OK;
}
} // namespace my_engineer
