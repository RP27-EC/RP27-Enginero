/**
 * @file mod_communication.hpp
 * @brief USART10传输与协议模块：DMA缓存、拆帧、字段编解码及传输统计。
 * @details 不创建任务，不判断业务包有效期，不安排发送频率，也不直接访问机构模块。
 *          System在任务上下文逐包接收通知，负责业务事件、命令状态及反馈发送策略。
 */
#ifndef MOD_COMMUNICATION_HPP
#define MOD_COMMUNICATION_HPP
#include "Communication/communication_protocol.hpp"
#include "inf_uart.hpp"
#include "stream_buffer.h"

namespace my_engineer {
class CCommunication {
public:
    /** @brief 一帧解码结果；仅packetID对应的成员有效，无动作执行或超时含义。 */
    struct SReceivedPacket {
        uint8_t packetID = 0;
        uint32_t receivedMs=0; ///< DMA到达时刻ms，内部元数据，不在线缆上传输。
        communication::SLauncherCtrlPack launcher;
        communication::SGimbalDualCtrlPack gimbal;
        communication::SRefereeInfoPack referee;
        communication::SGripperCtrlPack gripper;
    };
    /** @brief System已经汇总好的反馈内容，模块只按协议编码。 */
    struct SFeedback {
        communication::SGimbalDualFeedbackPack gimbal;
        communication::SLauncherFeedbackPack launcher;
        communication::SGripperFeedbackPack gripper;
        uint8_t receivedMask = 0; ///< 0xFE低4位，各包接收有效状态由System填写。
        communication::ELinkStatus link = communication::ELinkStatus::RESET;
    };
    struct SStatistics {
        uint32_t rxFrames = 0;       ///< 已解码控制帧数，业务是否接受由System另行统计。
        uint32_t rxIgnored = 0;      ///< 对端发来非主板控制方向包的次数。
        uint32_t rxDroppedBytes = 0; ///< ISR环形缓存不足而丢失的字节数。
        uint32_t rxInvalidHeaders = 0; ///< 帧头长度或ID不一致次数。
        uint32_t uartRestarts = 0;   ///< UART错误后的恢复尝试次数。
        uint32_t rxOverflowEvents=0,uartErrorEvents=0,staleChunks=0; ///< 溢出、串口错误事件及过期数据块次数。
        uint32_t txErrors = 0;       ///< 已空闲时实际发送提交失败次数。
    };
    // 两类回调均在接收任务中调用，不在ISR中执行；payload解码结果不得保存其引用。
    using PacketCallback = std::function<void(const SReceivedPacket &, TickType_t)>;
    using ResetCallback = std::function<void(bool)>; ///< true为UART错误，false为接收缓存溢出。

    EAppStatus Init(CInfUART &uart,uint32_t receiveMaxAgeMs); ///< 绑定已注册接口及最大数据年龄ms，登记ISR回调，不启动DMA；年龄由通信config传入。
    EAppStatus SetCallbacks(const PacketCallback &packet, const ResetCallback &reset);
    EAppStatus StartReceive(); ///< 最高优先级接收任务启动后调用一次。
    void ReceiveOnce();       ///< 有界处理一次缓存；循环和延时由Tasks负责。
    bool IsTxIdle() const;
    EAppStatus TransmitFeedback(const SFeedback &feedback, uint8_t mask);
    SStatistics GetStatistics() const;
private:
    void ReceiveFromISR_(DataBuffer<uint8_t> &data, size_t size);
    void DecodePacket_(uint8_t id, const uint8_t *payload, TickType_t now);
    void ResetReceive_(bool linkOffline);
    CInfUART *uart_ = nullptr;
    PacketCallback packetCallback_;
    ResetCallback resetCallback_;
    SStatistics statistics_{};
    communication::CFrameParser parser_;
    static constexpr size_t RX_CHUNK_BYTES=32,RX_CHUNK_COUNT=16;
    struct SChunk {uint32_t receivedMs=0;uint16_t size=0;uint8_t bytes[RX_CHUNK_BYTES]{};};
    uint8_t rxStorage_[sizeof(SChunk)*RX_CHUNK_COUNT+1]{}; ///< 16份32B及到达时间，额外1B区分空满。
    uint32_t receiveMaxAgeMs_=0,lastChunkMs_=0,frameArrivalMs_=0;
    bool chunkSeen_=false,uartErrorSeen_=false;
    StaticStreamBuffer_t rxControl_{};
    StreamBufferHandle_t rxStream_ = nullptr;
    volatile bool rxOverflow_ = false;
    uint8_t sequence_ = 0; ///< 成功提交后递增的帧序号，255后自然回绕。
};
} // namespace my_engineer
#endif
