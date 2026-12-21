/** @file mod_gimbal.cpp @brief 双云台独立控制、图传IMU跟随/机械降级与2006正向归位。 */
#include "Gimbal/mod_gimbal.hpp"
#include <cmath>
#include <cstring>
namespace my_engineer {
namespace {
/** @brief 计算角度差的[-180,180]代表值；只用于姿态误差，机械有限行程不使用绕圈捷径。 */
float Wrap(float x) { x=std::fmod(x+180.0f,360.0f);if(x<0)x+=360;return x-180; }
/** @brief 检查条件连续成立时长；条件撤销即清标志，所有时间为同一HAL毫秒时基。 */
bool Stable(bool condition,bool &timing,uint32_t &since,uint32_t now,uint32_t duration) {
    if(!condition){timing=false;return false;}if(!timing){timing=true;since=now;}return uint32_t(now-since)>=duration;
}
/** @brief 由Yaw/Pitch/Roll°生成w/x/y/z四元数；X向前、Z向上，正Pitch表示抬头，CMSIS完成乘法。 */
void Rotation(float yaw,float pitch,float roll,float *q) {
    const float y=yaw*GimbalDegToRad*0.5f,p=-pitch*GimbalDegToRad*0.5f,r=roll*GimbalDegToRad*0.5f;
    const float qz[4]={std::cos(y),0,0,std::sin(y)},qy[4]={std::cos(p),0,std::sin(p),0},qx[4]={std::cos(r),std::sin(r),0,0};
    float temp[4];arm_quaternion_product_single_f32(qz,qy,temp);arm_quaternion_product_single_f32(temp,qx,q);
}
/** @brief 取得单位四元数的逆；输出不得与输入共用数组，结果用于坐标方向反向变换。 */
void Inverse(const float *q,float *out) {out[0]=q[0];out[1]=-q[1];out[2]=-q[2];out[3]=-q[3];}
/** @brief 使用现成CMSIS四元数转矩阵运算旋转一个三维向量，输入输出可独立使用。 */
void Rotate(const float *q,const float *v,float *out) {
    float m[9];arm_quaternion2rotation_f32(q,m,1);
    for(size_t i=0;i<3;++i)out[i]=m[3*i]*v[0]+m[3*i+1]*v[1]+m[3*i+2]*v[2];
}
/** @brief 由有符号轴映射生成安装旋转四元数；配置已通过右手坐标校验，复用CMSIS矩阵转换。 */
void AxisRotation(const int32_t *map,float *q) {
    float matrix[9]{};
    for(size_t i=0;i<3;++i)matrix[3*i+size_t(std::abs(map[i])-1)]=map[i]>0?1.0f:-1.0f;
    arm_rotation2quaternion_f32(matrix,q,1);
}
/** @brief 将单位方向向量转换为yaw/pitch°；正Pitch抬头，不假设Roll为零。 */
void Aim(const float *v,float *angles) {angles[0]=std::atan2(v[1],v[0])*GimbalRadToDeg;angles[1]=std::atan2(v[2],std::hypot(v[0],v[1]))*GimbalRadToDeg;}
/** @brief 从单位四元数得到光轴方向，光轴为局部+X；用于姿态反馈和图传跟随目标。 */
void Forward(const float *q,float *v) {const float x[3]={1,0,0};Rotate(q,x,v);}
/** @brief 检查影响坐标含义的参数是否变化；发生改变后重新接管，避免沿用旧零位误差。 */
bool GeometryChanged(const SGimbalConfig &a,const SGimbalConfig &b) {
    for(size_t i=0;i<4;++i)if(a.axis[i].direction!=b.axis[i].direction || a.axis[i].gearRatio!=b.axis[i].gearRatio || a.axis[i].zeroMotorDeg!=b.axis[i].zeroMotorDeg)return true;
    for(size_t i=0;i<3;++i)if(a.imuAxisMap[i]!=b.imuAxisMap[i]||a.imuMountDeg[i]!=b.imuMountDeg[i]||a.imuZeroDeg[i]!=b.imuZeroDeg[i]||a.visualBaseDeg[i]!=b.visualBaseDeg[i])return true;
    return false;
}
}
/** @brief 清两个PID并用当前实际位置/速度建立内部目标，模式或有效性边沿只调用一次。 */
void CModGimbal::Capture(size_t i,float angle,float speed) {
    PID_Reset(&axis_[i].position);PID_Reset(&axis_[i].speed);
    axis_[i].reference=angle;axis_[i].velocity=speed; // 保留有效输出起点，下一周期按变化率平滑接管。
    info.plannedDeg[i]=angle;info.plannedSpeedDegS[i]=speed;
}
/** @brief 清轴运行状态并立即置0输出；持续失能只维持0，不反复清积分。 */
void CModGimbal::StopAxis(size_t i) {
    if(axis_[i].output!=0 || axis_[i].velocity!=0)Capture(i,info.angleDeg[i],0);
    axis_[i].output=info.output[i]=0;
}
/** @brief 仅推进角度参考和位置PID，返回该坐标系的角速度目标；不更新速度环或输出。 */
float CModGimbal::PlanSpeed(size_t i,float target,float angle,float speed,const SGimbalAxisConfig &p,float dt,bool mechanicalLimit) {
    auto &a=axis_[i];
    PID_UpdateParameters(&a.position,p.positionPid.kp,p.positionPid.ki,p.positionPid.kd,p.positionPid.integralLimit,std::min(p.positionPid.outputLimit,p.maxSpeedDegS),0.001f);
    PID_UpdateParameters(&a.speed,p.speedPid.kp,p.speedPid.ki,p.speedPid.kd,p.speedPid.integralLimit,std::min(p.speedPid.outputLimit,p.outputLimit),0.001f);
    if(!mechanicalLimit)a.reference=angle+Wrap(a.reference-angle); // 姿态跨±180°时保持参考连续。
    const float goal=mechanicalLimit?std::clamp(target,p.minDeg,p.maxDeg):angle+Wrap(target-angle);
    info.targetClamped[i]=mechanicalLimit&&goal!=target;info.targetDeg[i]=goal;
    const float error=goal-a.reference;
    const float desired=std::copysign(std::min(p.maxSpeedDegS,std::sqrt(2*p.maxAccelerationDegSS*std::fabs(error))),error);
    const float next=std::clamp(desired,a.velocity-p.maxAccelerationDegSS*dt,a.velocity+p.maxAccelerationDegSS*dt);
    const float step=0.5f*(a.velocity+next)*dt;
    if(error*step>=0 && std::fabs(step)>=std::fabs(error)){a.reference=goal;a.velocity=0;}
    else {a.reference+=step;a.velocity=next;}
    const float positionTarget=mechanicalLimit?a.reference:angle+Wrap(a.reference-angle);
    float correction=PID_CalcWithDerivative(&a.position,positionTarget,positionTarget-angle,a.velocity-speed);
    const float requested=std::clamp(correction+a.velocity,-p.maxSpeedDegS,p.maxSpeedDegS);
    info.plannedDeg[i]=a.reference;info.plannedSpeedDegS[i]=a.velocity;
    return requested;
}
/** @brief 按输出轴角速度目标计算速度PID与输出变化率，始终执行真实机械角限位。 */
float CModGimbal::SpeedOutput(size_t i,float requested,float speed,const SGimbalAxisConfig &p,float dt) {
    auto &a=axis_[i];
    requested=std::clamp(requested,-p.maxSpeedDegS,p.maxSpeedDegS);
    // angleDeg始终来自电机编码器换算；陀螺仪姿态即使处于另一角度，也不能绕过机械限位。
    const bool upper=info.angleDeg[i]>=p.maxDeg, lower=info.angleDeg[i]<=p.minDeg;
    if((upper&&requested>0)||(lower&&requested<0)) {
        requested=0;PID_Reset(&a.position);PID_Reset(&a.speed);info.targetClamped[i]=true;
    }
    const float raw=PID_Calc(&a.speed,requested,speed);
    a.output=std::clamp(raw,a.output-p.outputSlewPerS*dt,a.output+p.outputSlewPerS*dt);
    // 最终输出再次限制方向，清除积分/斜坡残留的向外驱动力；向内退回仍按正常斜坡控制。
    if((upper&&a.output>0)||(lower&&a.output<0)) {
        a.output=0;PID_Reset(&a.speed);info.targetClamped[i]=true;
    }
    return std::clamp(a.output,-p.outputLimit,p.outputLimit);
}
/** @brief 限速限加速度推进内部角度目标，位置与速度环生成最终输出并限制输出变化率。 */
float CModGimbal::Control(size_t i,float target,float angle,float speed,const SGimbalAxisConfig &p,float dt,bool mechanicalLimit) {
    return SpeedOutput(i,PlanSpeed(i,target,angle,speed,p,dt,mechanicalLimit),speed,p,dt);
}
/** @brief 将2006归位故障锁存并撤销图传输出；只能通过新的总使能边沿或显式归位请求重试。 */
void CModGimbal::FailHome() {
    info.home=EHome::FAULT;info.homed=false;++info.homeFailures;StopAxis(3);homeTiming_=arriveTiming_=false;
}
/** @brief 按正向寻位、顶紧确认、回退到0推进归位；所有距离使用最终输出轴°。 */
void CModGimbal::UpdateHome(const SInput &in,const SGimbalConfig &p,uint32_t now,float dt) {
    const auto &a=p.axis[3];const double countsPerDeg=8192.0*a.gearRatio/360.0;
    switch(info.home) {
    case EHome::UNHOMED:
        seekStart_=in.pitchEncoder;stateMs_=now;info.home=EHome::SEEK;++info.homeStarts;
        homeTiming_=arriveTiming_=false;Capture(3,info.angleDeg[3],info.speedDegS[3]);
        // 切到SEEK后同周期开始速度闭环，寻位不采用尚未建立的机械位置限位。
        [[fallthrough]];
    case EHome::SEEK: {
        const float speedTarget=p.homeSeekSpeedDegS;
        auto &pid=axis_[3].speed;const auto &sp=a.speedPid;
        PID_UpdateParameters(&pid,sp.kp,sp.ki,sp.kd,sp.integralLimit,std::min(p.homeCurrentLimit,a.outputLimit),0.001f);
        axis_[3].velocity=std::min(speedTarget,axis_[3].velocity+a.maxAccelerationDegSS*dt);
        info.output[3]=PID_Calc(&pid,axis_[3].velocity,info.speedDegS[3]);
        axis_[3].output=info.output[3];
        const bool tight=std::fabs(info.speedDegS[3])<=p.homeStallSpeedDegS&&std::abs(in.pitchCurrent)>=p.homeStallCurrent;
        if(Stable(tight,homeTiming_,homeSince_,now,p.homeConfirmMs)) {
            info.pitchZeroCounts=double(in.pitchEncoder)-a.direction*p.homeBackoffDeg*countsPerDeg;
            info.angleDeg[3]=p.homeBackoffDeg;info.home=EHome::BACKOFF;stateMs_=now;
            Capture(3,p.homeBackoffDeg,info.speedDegS[3]);info.output[3]=0;arriveTiming_=false;
        } else if(uint32_t(now-stateMs_)>=p.homeSeekTimeoutMs || std::fabs(double(in.pitchEncoder-seekStart_))/countsPerDeg>p.homeMaxTravelDeg)FailHome();
        break;
    }
    case EHome::BACKOFF:
        info.output[3]=std::clamp(Control(3,0,info.angleDeg[3],info.speedDegS[3],a,dt,true),-p.homeCurrentLimit,p.homeCurrentLimit);
        if(Stable(std::fabs(info.angleDeg[3])<=p.homeArrivedDeg&&std::fabs(info.speedDegS[3])<=p.homeArrivedSpeedDegS,
                  arriveTiming_,arriveSince_,now,p.homeArrivedStableMs)) {
            info.home=EHome::READY;info.homed=true;Capture(3,info.angleDeg[3],info.speedDegS[3]);info.output[3]=0;
        } else if(uint32_t(now-stateMs_)>=p.homeBackoffTimeoutMs)FailHome();
        break;
    default:break;
    }
}
/** @brief 执行一个1ms机构周期；读取配置快照、检测边沿、推进归位/四轴闭环并更新输出，不发送CAN。 */
void CModGimbal::Update(const SInput &in,const SGimbalConfig &p,uint32_t now) {
    float dt=lastMs_?std::clamp(uint32_t(now-lastMs_)*0.001f,0.001f,0.01f):0.001f;lastMs_=now;
    if(!ValidGimbalConfig(p)) {
        for(size_t i=0;i<4;++i)StopAxis(i);
        info.shootActive=info.visualActive=false;previousShoot_=previousVisual_=false;
        info.shootReason=info.visualReason=EReason::PARAMETER;return;
    }
    bool geometryEdge=geometrySeen_&&GeometryChanged(p,geometry_);
    if(geometrySeen_&&(p.axis[3].direction!=geometry_.axis[3].direction||p.axis[3].gearRatio!=geometry_.axis[3].gearRatio||p.homeBackoffDeg!=geometry_.homeBackoffDeg)) {
        info.home=EHome::UNHOMED;info.homed=false;
    }
    geometry_=p;geometrySeen_=true;
    for(size_t i=0;i<3;++i) {
        info.angleDeg[i]=p.axis[i].direction*(in.motorAngleDeg[i]-p.axis[i].zeroMotorDeg)/p.axis[i].gearRatio;
        info.speedDegS[i]=p.axis[i].direction*in.motorSpeedDegS[i]/p.axis[i].gearRatio;
    }
    info.speedDegS[3]=p.axis[3].direction*in.motorSpeedDegS[3]/p.axis[3].gearRatio;
    const bool newPitch=in.pitchSequence!=pitchSeq_||!pitchSeen_;
    if(in.online[3]&&newPitch) {
        if(pitchSeen_&&uint32_t(in.pitchTimestampMs-pitchTick_)>=p.motorTimeoutMs) {info.home=EHome::UNHOMED;info.homed=false;}
        pitchTick_=in.pitchTimestampMs;pitchSeq_=in.pitchSequence;pitchSeen_=true;
    }
    if(!in.online[3]&&info.home!=EHome::FAULT) {info.home=EHome::UNHOMED;info.homed=false;}
    info.angleDeg[3]=p.axis[3].direction*float(double(in.pitchEncoder)-info.pitchZeroCounts)*360.0f/(8192.0f*p.axis[3].gearRatio);
    std::copy_n(in.online,4,info.online);
    const bool enabled=in.valid&&in.enable;
    const bool enableRise=enabled&&!previousEnable_;
    const bool commandEdge=in.commandEpoch!=epoch_;
    const bool modeEdge=in.gyroMode!=previousMode_;
    if(!startupDone_&&now>=p.startupQuietMs)startupDone_=true;
    const bool quiet=!startupDone_;
    if(enableRise||commandEdge||modeEdge||geometryEdge)++info.transitions;
    const bool reset=homeRequest==1;homeRequest=0;
    if((reset||enableRise)&&enabled && (reset||info.home==EHome::FAULT)) {info.home=EHome::UNHOMED;info.homed=false;}
    const bool visualReady=enabled&&!quiet&&in.online[2]&&in.online[3]&&in.driveReady[2]&&!in.fault[2]&&!in.fault[3];
    const bool shootReady=enabled&&!quiet&&in.online[0]&&in.online[1]&&in.driveReady[0]&&in.driveReady[1]&&!in.fault[0]&&!in.fault[1]&&(!in.gyroMode||in.imuValid);
    info.imuReady=in.imuValid;
    float shotQ[4]={1,0,0,0},forward[3]={1,0,0},worldRate[3]{};
    if(in.imuValid) {
        float mount[4],mountInv[4],axisMap[4],trim[4],zero[4],zeroInv[4],raw[4],temp[4];
        // M=安装微调*轴映射，将原始传感器向量转到云台本体；姿态用右乘inverse(M)，角速度用M。
        AxisRotation(p.imuAxisMap,axisMap);
        Rotation(p.imuMountDeg[0],p.imuMountDeg[1],p.imuMountDeg[2],trim);
        arm_quaternion_product_single_f32(trim,axisMap,mount);Inverse(mount,mountInv);
        Rotation(p.imuZeroDeg[0],p.imuZeroDeg[1],p.imuZeroDeg[2],zero);Inverse(zero,zeroInv);
        arm_quaternion_normalize_f32(in.quaternion,raw,1);
        arm_quaternion_product_single_f32(raw,mountInv,temp);arm_quaternion_product_single_f32(zeroInv,temp,shotQ);
        Forward(shotQ,forward);Aim(forward,info.imuAngleDeg);
        float shotRate[3];Rotate(mount,in.gyroRadS,shotRate);Rotate(shotQ,shotRate,worldRate);
        const float dx=worldRate[1]*forward[2]-worldRate[2]*forward[1];
        const float dy=worldRate[2]*forward[0]-worldRate[0]*forward[2];
        const float dz=worldRate[0]*forward[1]-worldRate[1]*forward[0];
        const float h=std::max(0.01f,std::hypot(forward[0],forward[1]));
        info.imuRateDegS[0]=(forward[0]*dy-forward[1]*dx)/(h*h)*GimbalRadToDeg;
        info.imuRateDegS[1]=(h*dz-forward[2]*(forward[0]*dx+forward[1]*dy)/h)*GimbalRadToDeg;
    }
    const bool shootEdge=shootReady!=previousShoot_||commandEdge||modeEdge||geometryEdge;
    if(shootEdge)for(size_t i=0;i<2;++i)Capture(i,in.gyroMode&&in.imuValid?info.imuAngleDeg[i]:info.angleDeg[i],in.gyroMode&&in.imuValid?info.imuRateDegS[i]:info.speedDegS[i]);
    info.shootActive=shootReady;
    if(shootReady) {
        info.shootGyroMode=in.gyroMode;
        if(!in.gyroMode) {
            for(size_t i=0;i<2;++i)info.output[i]=Control(i,in.targetDeg[i],info.angleDeg[i],info.speedDegS[i],p.axis[i],dt,true);
        } else {
            // 由真实关节与IMU求世界转轴，将姿态yaw/pitch速度映射为两个执行轴速度。
            // 避免基座有Roll时将世界yaw纠偏直接施加到错误的机械轴。
            float bs[4],invBs[4],wb[4],z[3]={0,0,1},y[3];
            Rotation(info.angleDeg[0],info.angleDeg[1],0,bs);Inverse(bs,invBs);
            arm_quaternion_product_single_f32(shotQ,invBs,wb);
            const float yaw=info.angleDeg[0]*GimbalDegToRad;
            const float pitchAxis[3]={std::sin(yaw),-std::cos(yaw),0};
            float yawAxis[3];Rotate(wb,z,yawAxis);Rotate(wb,pitchAxis,y);
            float jac[4];
            for(size_t j=0;j<2;++j) {
                const float *axis=j==0?yawAxis:y;
                const float dx=axis[1]*forward[2]-axis[2]*forward[1];
                const float dy=axis[2]*forward[0]-axis[0]*forward[2];
                const float dz=axis[0]*forward[1]-axis[1]*forward[0];
                const float h=std::max(0.01f,std::hypot(forward[0],forward[1]));
                jac[j]=(forward[0]*dy-forward[1]*dx)/(h*h);
                jac[2+j]=h*dz-forward[2]*(forward[0]*dx+forward[1]*dy)/h;
            }
            const float determinant=jac[0]*jac[3]-jac[1]*jac[2];
            if(!std::isfinite(determinant)||std::fabs(determinant)<p.minKinematicDeterminant) {
                info.shootActive=false;StopAxis(0);StopAxis(1);
            } else {
                float requested[2];
                for(size_t i=0;i<2;++i)requested[i]=PlanSpeed(i,in.targetDeg[i],info.imuAngleDeg[i],info.imuRateDegS[i],p.axis[i],dt,false);
                const float targetJoint[2]={(jac[3]*requested[0]-jac[1]*requested[1])/determinant,(-jac[2]*requested[0]+jac[0]*requested[1])/determinant};
                const float actualJoint[2]={(jac[3]*info.imuRateDegS[0]-jac[1]*info.imuRateDegS[1])/determinant,(-jac[2]*info.imuRateDegS[0]+jac[0]*info.imuRateDegS[1])/determinant};
                for(size_t i=0;i<2;++i)info.output[i]=SpeedOutput(i,targetJoint[i],actualJoint[i],p.axis[i],dt);
            }
        }
    } else {StopAxis(0);StopAxis(1);}
    info.shootReason=!in.valid?EReason::COMMAND:!in.enable?EReason::DISABLED:quiet?EReason::QUIET:!in.online[0]||!in.online[1]?EReason::OFFLINE:in.fault[0]||in.fault[1]||!in.driveReady[0]||!in.driveReady[1]?EReason::DRIVE:in.gyroMode&&!in.imuValid?EReason::IMU:shootReady&&!info.shootActive?EReason::KINEMATIC:EReason::NONE;
    if(visualReady&&(info.home==EHome::UNHOMED||info.home==EHome::SEEK||info.home==EHome::BACKOFF))UpdateHome(in,p,now,dt);
    if(!visualReady&&(info.home==EHome::SEEK||info.home==EHome::BACKOFF)) {
        // 失能中断归位可以在下一次有效使能重新开始；故障超时则由FailHome锁存。
        info.home=EHome::UNHOMED;info.homed=false;homeTiming_=arriveTiming_=false;
    }
    const bool visualActive=visualReady&&info.home==EHome::READY;
    // 只有发射侧实际取得运行许可时才跟随；有新鲜反馈但未使能、使能超时或姿态奇异时，图传仍独立接收主板目标。
    const bool follow=in.gyroMode&&in.imuValid&&info.shootActive&&visualActive;
    const auto source=follow?EVisualSource::IMU_FOLLOW:EVisualSource::MECHANICAL_TARGET;
    const bool visualEdge=visualActive!=previousVisual_||source!=info.visualSource||commandEdge||geometryEdge;
    if(source!=info.visualSource)++info.sourceTransitions;
    if(visualEdge){Capture(2,info.angleDeg[2],info.speedDegS[2]);if(info.home==EHome::READY)Capture(3,info.angleDeg[3],info.speedDegS[3]);}
    info.visualSource=source;info.visualActive=visualActive;
    float target[2]={in.targetDeg[0],in.targetDeg[1]};
    if(follow) {
        // R_WS为IMU修正后发射姿态，R_BS来自真实发射电机；R_WB=R_WS*inverse(R_BS)。
        float bs[4],invBs[4],wb[4],invWb[4],bv[4],invBv[4],temp[3],local[3];
        Rotation(info.angleDeg[0],info.angleDeg[1],0,bs);Inverse(bs,invBs);
        arm_quaternion_product_single_f32(shotQ,invBs,wb);Inverse(wb,invWb);
        Rotation(p.visualBaseDeg[0],p.visualBaseDeg[1],p.visualBaseDeg[2],bv);Inverse(bv,invBv);
        Rotate(invWb,forward,temp);Rotate(invBv,temp,local);Aim(local,target);
        target[0]=info.angleDeg[2]+Wrap(target[0]-info.angleDeg[2]); // 先选邻近等效角，再按真实机械限位裁剪。
        // 估算图传实际姿态
        float vc[4],bc[4],wc[4],vf[3];Rotation(info.angleDeg[2],info.angleDeg[3],0,vc);
        arm_quaternion_product_single_f32(bv,vc,bc);arm_quaternion_product_single_f32(wb,bc,wc);
        Forward(wc,vf);Aim(vf,info.visualEstimatedDeg);
        for(size_t i=0;i<2;++i)info.syncErrorDeg[i]=Wrap(info.imuAngleDeg[i]-info.visualEstimatedDeg[i]);
    } else {info.syncErrorDeg[0]=info.syncErrorDeg[1]=0;syncTiming_=false;}
    info.syncFault=Stable(follow&&(std::fabs(info.syncErrorDeg[0])>p.syncErrorDeg||std::fabs(info.syncErrorDeg[1])>p.syncErrorDeg),syncTiming_,syncSince_,now,p.syncConfirmMs);
    if(visualActive)for(size_t i=2;i<4;++i)info.output[i]=Control(i,target[i-2],info.angleDeg[i],info.speedDegS[i],p.axis[i],dt,true);
    else {
        StopAxis(2);
        if(!visualReady || (info.home!=EHome::SEEK&&info.home!=EHome::BACKOFF))StopAxis(3);
    }
    info.visualReason=!in.valid?EReason::COMMAND:!in.enable?EReason::DISABLED:quiet?EReason::QUIET:!in.online[2]||!in.online[3]?EReason::OFFLINE:in.fault[2]||in.fault[3]||!in.driveReady[2]?EReason::DRIVE:info.home!=EHome::READY?EReason::HOME:EReason::NONE;
    previousShoot_=info.shootActive;previousVisual_=visualActive;previousMode_=in.gyroMode;previousEnable_=enabled;previousImu_=in.imuValid;epoch_=in.commandEpoch;
}
} // namespace my_engineer
