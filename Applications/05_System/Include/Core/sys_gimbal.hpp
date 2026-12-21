/** @file sys_gimbal.hpp @brief 云台系统：真实设备快照、独立许可、IMU恢复确认及0xFC反馈。 */
#pragma once
#include "Gimbal/mod_gimbal.hpp"
#include "imu/dev_atom_imu.hpp"
#include "mtr/motor.hpp"
#include "Board_Link/sys_board_link.hpp"
namespace my_engineer {
class CSystemGimbal {
public:
    struct SInfo {
        bool commandValid=false,imuFresh=false,imuReady=false,dmReady[3]{},enableExpired[3]{},canFault[2]{}; ///< 两组CAN输出故障分别锁存，总使能新上升沿清除。
        uint32_t imuAgeMs=0,cycles=0,txErrors=0,modeEdges=0,enableEdges=0;
        uint32_t sourceGeneration=0;
        EAppStatus lastPitchTx=APP_RESET;
    } info;
    /** @brief 绑定现有模块、UART7 IMU和四轴设备；创建CAN2 ID3电流槽位发送节点，不开始运动。 */
    EAppStatus Init(CModGimbal &,CDevAtomImu &,CSystemBoardLink &,CDevMtrDM_MIT &,CDevMtrDM_MIT &,CDevMtrDM_MIT &,CDevMtrM2006 &);
    /** @brief 调度器启动后开始UART7接收，发送四轴零输出并禁用DM；不清除用户姿态零位。 */
    void Start();
    /** @brief 每1ms读取命令、IMU与CAN快照，分别管理两套许可，调用机构并发送0xFC反馈。 */
    void Update();
private:
    struct SDrive {bool requested=false,accepted=false,expired=false,wasOnline=false;uint32_t start=0,last=0,baseline=0;};
    SDrive drive_[3]{};
    CModGimbal *module_=nullptr;
    CDevAtomImu *imu_=nullptr;
    CSystemBoardLink *link_=nullptr;
    CDevMtrDM_MIT *dm_[3]{};
    CDevMtrM2006 *pitch_=nullptr;
    CInfCAN::CCanTxNode pitchTx_;
    bool imuTiming_=false,lastEnable_=false,lastMode_=false,startupDone_=false;
    CDevAtomImu::SStatistics previousImuStatistics_{}; ///< 设备累计事件差值归集，不按1ms重复记错。
    uint32_t imuSince_=0,imuGeneration_=0,lastImuSequence_=0,lastImuMs_=0;
    /** @brief 依据使能与新反馈确认管理单台DM；等待时零MIT，撤销时立即零MIT+FD并周期重发。 */
    bool ManageDrive(size_t i,bool request,bool online,const CDevMtrDM_MIT::SFeedback &,const SGimbalConfig &,uint32_t now);
    /** @brief 汇总2006 ID3电流到CAN2 0x200 byte4~5，其它槽位置0；记录提交状态与错误数。 */
    void SendPitch(int16_t current);
};
} // namespace my_engineer
