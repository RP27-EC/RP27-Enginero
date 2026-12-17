/**
 * @file mtr_m3508.hpp
 * @author Fish_Joe (2328339747@qq.com)
 * @brief 定义基于DJI电机设备类的M3508电机设备类
 * @version 1.0
 * @date 2024-11-02
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef MTR_M3508_HPP
#define MTR_M3508_HPP

#include "mtr_dji.hpp"

namespace my_engineer {

/**
 * @brief M3508电机设备类
 * 
 */
class CDevMtrM3508 : public CDevMtrDJI{
public:
    struct SFeedback {
        int64_t totalEncoder = 0; ///< 跨零累计转子计数；首帧以原始编码器为起点。
        int16_t speedRpm = 0, current = 0;
        uint8_t temperature = 0;
        uint32_t timestamp = 0, sequence = 0;
        bool hasReceived = false; ///< 首帧时刻可以为0，不以timestamp==0判断离线。
    };
    /**
     * @brief 读取最近一次已解码的M3508反馈。
     * @details 返回累计转子计数、速度、电流、温度和真实收包元数据；由该电机所属控制任务先Update再读取，不在此函数重新解码。
     * @return 最近已解码反馈副本；hasReceived表示是否收到过真实首帧。
     */
    SFeedback GetFeedback() const { return feedback_; } ///< 只由所属控制任务更新并读取。
    /**
     * @brief 查询电机已绑定的CAN接口标识。
     * @details 读取接收节点注册时保存的接口ID，供配置层核对绑定及建立统一电流发送节点。
     * @return 当前CAN接口ID。
     */
    EInterfaceID GetCanInterfaceID() const { return canRxNode_.canInterfaceId; }
private:
    uint32_t decodedSequence_ = 0;
    bool decoded_ = false;
    int32_t previousEncoder_ = 0;
    SFeedback feedback_{};
    /**
     * @brief 解码一份新的M3508 CAN反馈。
     * @details 临界区内复制数据与序号，跳过未收首帧及重复帧；按编码器跨零差值维护64位位置，并发布速度、电流和时间戳。
     */
    void UpdateHandler_() override {
        if (deviceStatus == APP_RESET) return;
        // CAN ISR写入8字节与序号；在短临界区内复制，避免半新半旧的反馈。
        uint8_t bytes[8]; uint32_t sequence, tick;
        taskENTER_CRITICAL();
        if (!canRxNode_.hasReceived || (decoded_ && decodedSequence_ == canRxNode_.rxSequence)) {
            taskEXIT_CRITICAL(); return;
        }
        std::copy_n(canRxNode_.dataBuffer.begin(), 8, bytes);
        sequence = canRxNode_.rxSequence; tick = canRxNode_.timestamp;
        taskEXIT_CRITICAL();
        const int32_t encoder = (uint16_t(bytes[0]) << 8) | bytes[1];
        if (decoded_) {
            int32_t delta = encoder - previousEncoder_;
            if (delta > 4096) delta -= 8192;
            if (delta < -4096) delta += 8192;
            feedback_.totalEncoder += delta;
        } else feedback_.totalEncoder = encoder;
        previousEncoder_ = encoder; decodedSequence_ = sequence; decoded_ = true;
        feedback_.speedRpm = int16_t((uint16_t(bytes[2]) << 8) | bytes[3]);
        feedback_.current = int16_t((uint16_t(bytes[4]) << 8) | bytes[5]);
        feedback_.temperature = bytes[6]; feedback_.timestamp = tick;
        feedback_.sequence = sequence; feedback_.hasReceived = true;
        motorData[DATA_ANGLE] = encoder;
        motorData[DATA_SPEED] = feedback_.speedRpm;
        motorData[DATA_CURRENT] = feedback_.current;
        motorData[DATA_POSIT] = useAngleToPosit_ ? static_cast<int32_t>(feedback_.totalEncoder) : 0;
        motorData[DATA_TEMP] = bytes[6]; motorData[DATA_ERR] = bytes[7];
        lastHeartbeatTime_ = tick;
        motorStatus = feedback_.speedRpm == 0 ? EMotorStatus::STOP : EMotorStatus::RUNNING;
    }

public:
    
    using SMtrInitParam_M3508 = SMtrInitParam_DJI;

    /**
     * @brief 设置M3508设备的电机型号。
     * @details 构造时只标识设备类型；CAN/ID注册由InitDevice完成，不发送电流。
     */
    CDevMtrM3508() { motorType = EMotorType::MTR_M3508; }
};
    
} // namespace my_engineer

#endif // MTR_M3508_HPP
