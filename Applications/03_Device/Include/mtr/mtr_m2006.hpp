/** @file mtr_m2006.hpp @brief M2006真实反馈解码及跨零累计位置，不在驱动内执行归位。 */
#pragma once
#include "mtr_dji.hpp"
namespace my_engineer {
class CDevMtrM2006 : public CDevMtrDJI {
public:
    struct SFeedback {
        int64_t totalEncoder=0; ///< 电机转子累计计数，输出轴换算及零位由机构模块管理。
        int16_t speedRpm=0, current=0; ///< 转子rpm、反馈电流原始码；current不是扭矩N·m。
        uint32_t timestampMs=0, sequence=0;
        bool valid=false;
    };
    using SMtrInitParam_M2006=SMtrInitParam_DJI;
    /** @brief 构造时只设置型号，设备注册由InitDevice执行，不发送任何控制帧。 */
    CDevMtrM2006() { motorType=EMotorType::MTR_M2006; }
    /** @brief 读取任务已解码的反馈副本；首帧时间可为0，在线判断应使用valid与年龄。 */
    SFeedback GetFeedback() const { return feedback_; }
    /** @brief 返回已注册CAN接口ID，供系统校验电流发送节点绑定。 */
    EInterfaceID GetCanInterfaceID() const { return canRxNode_.canInterfaceId; }
private:
    SFeedback feedback_{};
    int32_t previousEncoder_=0;
    /** @brief 仅解码新CAN序号；临界区复制8B快照，跨8192零点累计64位位置并更新速度与电流。 */
    void UpdateHandler_() override {
        if(deviceStatus==APP_RESET) return;
        uint8_t b[8]; uint32_t seq,tick;
        taskENTER_CRITICAL();
        if(!canRxNode_.hasReceived || (feedback_.valid && feedback_.sequence==canRxNode_.rxSequence)) {taskEXIT_CRITICAL();return;}
        std::copy_n(canRxNode_.dataBuffer.begin(),8,b); seq=canRxNode_.rxSequence;tick=canRxNode_.timestamp;
        taskEXIT_CRITICAL();
        const int32_t angle=(uint16_t(b[0])<<8)|b[1];
        if(feedback_.valid) {
            int32_t delta=angle-previousEncoder_; if(delta>4096)delta-=8192; if(delta<-4096)delta+=8192;
            feedback_.totalEncoder+=delta;
        } else feedback_.totalEncoder=angle;
        previousEncoder_=angle;
        feedback_.speedRpm=int16_t((uint16_t(b[2])<<8)|b[3]);
        feedback_.current=int16_t((uint16_t(b[4])<<8)|b[5]);
        feedback_.timestampMs=tick;feedback_.sequence=seq;feedback_.valid=true;
        motorData[DATA_ANGLE]=angle;motorData[DATA_SPEED]=feedback_.speedRpm;
        motorData[DATA_CURRENT]=feedback_.current;motorData[DATA_TORQUE]=feedback_.current;
        motorData[DATA_POSIT]=useAngleToPosit_?int32_t(feedback_.totalEncoder):0;lastHeartbeatTime_=tick;
        motorStatus=feedback_.speedRpm==0?EMotorStatus::STOP:EMotorStatus::RUNNING;
    }
};
} // namespace my_engineer
