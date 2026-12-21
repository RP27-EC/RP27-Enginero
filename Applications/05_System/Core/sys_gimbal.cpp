/** @file sys_gimbal.cpp @brief 主板目标与两套独立云台之间的协调，UART7 IMU失效只撤销姿态许可。 */
#include "Core/sys_gimbal.hpp"
#include "Core/sys_diagnostics.hpp"
namespace my_engineer {
/** @brief 绑定现有模块、UART7 IMU和四轴设备；创建CAN2 ID3电流槽位发送节点，不开始运动。 */
EAppStatus CSystemGimbal::Init(CModGimbal &m,CDevAtomImu &imu,CSystemBoardLink &link,CDevMtrDM_MIT &sy,CDevMtrDM_MIT &sp,CDevMtrDM_MIT &vy,CDevMtrM2006 &vp) {
    if(module_)return APP_ERROR;
    module_=&m;imu_=&imu;link_=&link;dm_[0]=&sy;dm_[1]=&sp;dm_[2]=&vy;pitch_=&vp;
    pitchTx_.InitTxNode(vp.GetCanInterfaceID(),0x200,CInfCAN::ECanFrameType::DATA,CInfCAN::ECanFrameDlc::DLC_8);return APP_OK;
}
/** @brief 汇总2006 ID3电流到CAN2 0x200 byte4~5，其它槽位置0；记录提交状态与错误数。 */
void CSystemGimbal::SendPitch(int16_t current) {
    uint8_t data[8]{};pitch_->FillCanTxBuffer(data,current);pitchTx_.Transmit(data);
    info.lastPitchTx=pitchTx_.lastTxStatus;if(info.lastPitchTx!=APP_OK){++info.txErrors;systemDiagnostics.Add(ESystemError::CAN2_TX);info.canFault[1]=true;}
}
/** @brief 调度器启动后开始UART7接收，发送四轴零输出并禁用DM；不清除用户姿态零位。 */
void CSystemGimbal::Start() {
    if(!module_)return;
    imu_->StartDevice();SendPitch(0);
    for(auto motor:dm_){motor->Control_MIT(0,0,0,0,0);motor->DisableMotor();}
}
/** @brief 依据使能与新反馈确认管理单台DM；等待时零MIT，撤销时立即零MIT+FD并周期重发。 */
bool CSystemGimbal::ManageDrive(size_t i,bool request,bool online,const CDevMtrDM_MIT::SFeedback &fb,const SGimbalConfig &p,uint32_t now) {
    auto &s=drive_[i];
    const auto recordTx=[this,i]() {if(dm_[i]->GetLastTransmitStatus()!=APP_OK){++info.txErrors;systemDiagnostics.Add(ESystemError::CAN2_TX);info.canFault[i<2?0:1]=true;}};
    const bool rising=request&&!s.requested;
    const bool recovered=online&&!s.wasOnline;s.wasOnline=online;
    if(rising||(request&&recovered)) {s.start=now;s.last=now-p.enableRetryMs;s.baseline=fb.sequence;s.accepted=false;s.expired=false;}
    const bool falling=!request&&s.requested;s.requested=request;
    if(!request) {
        if(falling||uint32_t(now-s.last)>=p.disableRetryMs){dm_[i]->Control_MIT(0,0,0,0,0);recordTx();dm_[i]->DisableMotor();recordTx();s.last=now;}
        s.accepted=false;s.expired=false;info.enableExpired[i]=false;systemDiagnostics.Observe(ErrorAt(ESystemError::DM_ENABLE_SHOOT_YAW,i),false);return false;
    }
    if(online&&fb.status==1&&fb.sequence!=s.baseline)s.accepted=true;
    if(!online||fb.HasFault()||fb.status!=1)s.accepted=false;
    if(!s.accepted&&uint32_t(now-s.start)>=p.enableWaitMs)s.expired=true;
    if(!s.accepted&&uint32_t(now-s.last)>=p.enableRetryMs) {
        dm_[i]->Control_MIT(0,0,0,0,0);recordTx();
        if(!s.expired&&!fb.HasFault())dm_[i]->EnableMotor();else dm_[i]->DisableMotor();recordTx();s.last=now;
    }
    systemDiagnostics.Observe(ErrorAt(ESystemError::DM_ENABLE_SHOOT_YAW,i),s.expired);
    info.enableExpired[i]=s.expired;return s.accepted&&!s.expired;
}
/** @brief 每1ms读取命令、IMU与CAN快照，分别管理两套许可，调用机构并发送0xFC反馈。 */
void CSystemGimbal::Update() {
    if(!module_)return;
    imu_->Poll();const auto imu=imu_->GetFeedback();const auto cmd=link_->GetCommands();const auto p=ReadTuning(gimbalConfig);
    CDevMtrDM_MIT::SFeedback fb[3];for(size_t i=0;i<3;++i){dm_[i]->Update();fb[i]=dm_[i]->GetFeedback();}
    pitch_->Update();const auto pitch=pitch_->GetFeedback();const uint32_t now=HAL_GetTick();const TickType_t tick=xTaskGetTickCount();
    const auto settings=link_->GetSettings();
    info.commandValid=link_->IsMasterOnline(cmd,tick)&&cmd.valid[1]&&TickType_t(tick-cmd.timestamp[1])<settings.controlTimeout&&std::isfinite(cmd.gimbal.yaw_rad)&&std::isfinite(cmd.gimbal.pitch_rad);
    const bool enable=info.commandValid&&cmd.gimbal.gimbal_enable;
    const bool mode=cmd.gimbal.ctrl_mode==communication::EGimbalCtrlMode::GYRO;
    if(enable&&!lastEnable_){info.canFault[0]=info.canFault[1]=false;}
    info.enableEdges=cmd.gimbalEnableEdges;
    info.modeEdges=cmd.gimbalModeEdges;
    lastEnable_=enable;lastMode_=mode;
    info.imuAgeMs=imu.valid?uint32_t(now-imu.receivedMs):UINT32_MAX;
    info.imuFresh=imu.valid&&info.imuAgeMs<p.imuTimeoutMs;
    systemDiagnostics.ObserveOnline(ESystemError::IMU_OFFLINE,info.imuFresh);
    const auto imuStats=imu_->statistics;
    systemDiagnostics.Add(ESystemError::UART7_ERROR,imuStats.uartErrorEvents-previousImuStatistics_.uartErrorEvents);
    systemDiagnostics.Add(ESystemError::UART7_OVERFLOW,imuStats.overflowEvents-previousImuStatistics_.overflowEvents);
    systemDiagnostics.Add(ESystemError::IMU_CRC,imuStats.crcErrors-previousImuStatistics_.crcErrors);
    systemDiagnostics.Add(ESystemError::IMU_INVALID,imuStats.invalidValues-previousImuStatistics_.invalidValues);
    previousImuStatistics_=imuStats;
    if(imu.generation!=imuGeneration_ || (imu.sequence!=lastImuSequence_&&lastImuSequence_&&uint32_t(imu.receivedMs-lastImuMs_)>=p.imuTimeoutMs))imuTiming_=false;
    if(!info.imuFresh)imuTiming_=false;
    if(info.imuFresh&&!imuTiming_){imuSince_=now;imuTiming_=true;}
    if(!startupDone_&&now>=p.startupQuietMs)startupDone_=true;
    info.imuReady=info.imuFresh&&imuTiming_&&uint32_t(now-imuSince_)>=p.imuRecoveryMs&&startupDone_;
    imuGeneration_=imu.generation;lastImuSequence_=imu.sequence;lastImuMs_=imu.receivedMs;info.sourceGeneration=imu.generation;
    CModGimbal::SInput in{};in.valid=info.commandValid;in.enable=cmd.gimbal.gimbal_enable;in.gyroMode=mode;in.commandEpoch=cmd.gimbalEpoch+cmd.safetyEpoch;
    in.targetDeg[0]=cmd.gimbal.yaw_rad*GimbalRadToDeg;in.targetDeg[1]=cmd.gimbal.pitch_rad*GimbalRadToDeg;
    if(!std::isfinite(in.targetDeg[0])||!std::isfinite(in.targetDeg[1]))in.valid=false;
    in.imuValid=info.imuReady;std::copy_n(imu.quaternion,4,in.quaternion);std::copy_n(imu.gyroRadS,3,in.gyroRadS);
    const bool validParams=ValidGimbalConfig(p),quiet=!startupDone_;
    for(size_t i=0;i<3;++i) {
        in.online[i]=fb[i].valid&&uint32_t(now-fb[i].timestampMs)<p.motorTimeoutMs;
        in.fault[i]=fb[i].HasFault();in.motorAngleDeg[i]=fb[i].angleRad*GimbalRadToDeg;in.motorSpeedDegS[i]=fb[i].speedRadS*GimbalRadToDeg;
    }
    in.online[3]=pitch.valid&&uint32_t(now-pitch.timestampMs)<p.motorTimeoutMs;
    in.driveReady[3]=in.online[3];in.motorSpeedDegS[3]=pitch.speedRpm*6.0f;
    in.pitchEncoder=pitch.totalEncoder;in.pitchCurrent=pitch.current;in.pitchTimestampMs=pitch.timestampMs;in.pitchSequence=pitch.sequence;
    for(size_t i=0;i<4;++i)systemDiagnostics.ObserveOnline(ErrorAt(ESystemError::MOTOR_SHOOT_YAW,i),in.online[i]);
    for(size_t i=0;i<3;++i)systemDiagnostics.Observe(ErrorAt(ESystemError::DM_FAULT_SHOOT_YAW,i),in.fault[i],in.online[i]);
    systemDiagnostics.Observe(ESystemError::GIMBAL_PARAMETER,!validParams);
    const bool shootRequest=enable&&in.valid&&validParams&&!quiet&&!info.canFault[0]&&(!mode||info.imuReady);
    const bool visualRequest=enable&&in.valid&&validParams&&!quiet&&!info.canFault[1]&&module_->info.home!=CModGimbal::EHome::FAULT;
    for(size_t i=0;i<3;++i) {
        const bool requested=i<2?shootRequest:visualRequest;
        info.dmReady[i]=in.driveReady[i]=ManageDrive(i,requested,in.online[i],fb[i],p,now);
    }
    if(info.canFault[0])in.fault[0]=in.fault[1]=true;
    if(info.canFault[1])in.fault[2]=in.fault[3]=true;
    module_->Update(in,p,now);
    systemDiagnostics.Observe(ESystemError::VISUAL_HOME_FAILED,module_->info.home==CModGimbal::EHome::FAULT);
    systemDiagnostics.Observe(ESystemError::KINEMATIC_INVALID,module_->info.shootReason==CModGimbal::EReason::KINEMATIC);
    const auto latest=link_->GetCommands();
    const bool finalPermit=enable&&link_->IsMasterOnline(cmd.safetyEpoch)&&latest.gimbalEpoch==cmd.gimbalEpoch&&latest.gimbal.gimbal_enable;
    if(!finalPermit) {
        module_->info.shootActive=module_->info.visualActive=false;
        for(size_t i=0;i<4;++i)module_->info.output[i]=0;
        for(size_t i=0;i<3;++i)ManageDrive(i,false,in.online[i],fb[i],p,now);
    }
    for(size_t i=0;i<3;++i) {
        const bool active=i<2?module_->info.shootActive:module_->info.visualActive;
        const float torque=active?module_->info.output[i]*p.axis[i].direction:0;
        if(in.driveReady[i]) {
            dm_[i]->Control_MIT(0,0,0,0,torque);
            if(dm_[i]->GetLastTransmitStatus()!=APP_OK){++info.txErrors;systemDiagnostics.Add(ESystemError::CAN2_TX);info.canFault[i<2?0:1]=true;}
        }
    }
    // 2006归位有独立运动许可，但仍要求主板总使能和图传侧反馈有效。
    const bool pitchAllowed=finalPermit&&in.valid&&validParams&&!quiet&&!info.canFault[1]&&in.online[2]&&in.online[3]&&in.driveReady[2]&&!in.fault[2];
    SendPitch(pitchAllowed?int16_t(std::clamp(module_->info.output[3]*p.axis[3].direction,-p.axis[3].outputLimit,p.axis[3].outputLimit)):0);
    if(info.canFault[0]) {
        module_->info.shootActive=false;module_->info.shootReason=CModGimbal::EReason::CAN;
        for(size_t i=0;i<2;++i){module_->info.output[i]=0;dm_[i]->Control_MIT(0,0,0,0,0);dm_[i]->DisableMotor();}
    }
    if(info.canFault[1]) {
        module_->info.visualActive=false;module_->info.visualReason=CModGimbal::EReason::CAN;
        module_->info.output[2]=module_->info.output[3]=0;dm_[2]->Control_MIT(0,0,0,0,0);dm_[2]->DisableMotor();
    }
    const auto &s=module_->info;communication::SGimbalDualFeedbackPack out{};
    out.yaw_online=in.online[0];out.pitch_online=in.online[1];out.gimbal_motor_online=in.online[2]&&in.online[3];
    out.gimbal_enable_status=s.shootActive||s.visualActive;
    const bool feedbackGyro=s.shootActive&&s.shootGyroMode&&info.imuReady; // 0xFC始终发射角，不切换到图传，不把失效IMU旧值继续作为当前姿态。
    out.ctrl_mode_status=feedbackGyro?communication::EGimbalCtrlMode::GYRO:communication::EGimbalCtrlMode::MECHANICAL;
    out.yaw_rad=(feedbackGyro?s.imuAngleDeg[0]:s.angleDeg[0])*GimbalDegToRad;
    out.pitch_rad=(feedbackGyro?s.imuAngleDeg[1]:s.angleDeg[1])*GimbalDegToRad;
    link_->SetGimbalFeedback(out);++info.cycles;
}
} // namespace my_engineer
