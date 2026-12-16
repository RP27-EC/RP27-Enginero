/**
 * @file mod_communication.hpp
 * @brief 通信模块：接收命令快照、反馈编码、双任务及通信统计。
 */
#ifndef MOD_COMMUNICATION_HPP
#define MOD_COMMUNICATION_HPP

#include "communication_protocol.hpp"
#include "inf_uart.hpp"
#include "stream_buffer.h"

namespace my_engineer {

/**
 * @brief 复用CInfUART驱动的副板通信模块。
 * @details ISR只将数据复制到静态StreamBuffer；接收任务每1ms解析和更新有效期，
 *          发送任务每1ms分频。模块只交接数据，不直接使能或控制电机。
 */
class CCommunication {
public:
    // 超时采用FreeRTOS tick；当前1tick=1ms，在配置层统一赋值。
    struct SSettings {
        TickType_t controlTimeout = pdMS_TO_TICKS(50);
        TickType_t refereeTimeout = pdMS_TO_TICKS(200);
        TickType_t linkTimeout = pdMS_TO_TICKS(100);
    };
    /** @brief 提供给Shoot/Gimbal/勾爪业务模块的完整命令快照。 */
    struct SCommands {
        communication::SLauncherCtrlPack launcher;
        communication::SGimbalDualCtrlPack gimbal;
        communication::SRefereeInfoPack referee;
        communication::SGripperCtrlPack gripper;
        bool valid[4]{};           ///< 按0x00~0x03索引：已收到且未超时，非动作执行ACK。
        TickType_t timestamp[4]{}; ///< 各包最近解析时刻，单位tick。
        uint32_t revision[4]{};    ///< 每收到对应包递增，用于识别更新。
        uint32_t triggerEdges = 0; // 单调计数，业务任务按差值消费上升沿。
        communication::ELinkStatus link = communication::ELinkStatus::RESET;
    };
    /**
     * @brief 业务层发布的反馈快照；初始化时均离线/未使能/未准备好。
     * @details 由一个汇总任务统一SetFeedback，避免多个任务覆盖彼此字段。
     */
    struct SFeedback {
        communication::SGimbalDualFeedbackPack gimbal;
        communication::SLauncherFeedbackPack launcher;
        communication::SGripperFeedbackPack gripper;
    };
    /** @brief 统计值均为累计值，32bit自然回绕；GetStatistics取得一致快照。 */
    struct SStatistics {
        uint32_t rxFrames = 0, rxIgnored = 0, rxDroppedBytes = 0, rxInvalidHeaders = 0;
        uint32_t uartRestarts = 0, txErrors = 0;
        uint32_t txDue[4]{};         ///< 按FC/FD/FB/FE索引，分频产生的发送请求次数。
        uint32_t txSubmitted[4]{};   ///< 成功提交DMA的包数，不等同于发送完成数。
        uint32_t txBusyDropped[4]{}; ///< 请求遇忙而跳过的次数；只保留待发类型，旧采样不排队。
    };

    // 在调度器启动前初始化并注册ISR回调；USART10仍保持CubeMX配置的115200。
    EAppStatus Init(CInfUART &uart, const SSettings &settings);
    void ReceiveTask();  ///< 独立接收任务入口，1ms周期，优先级31。
    void TransmitTask(); ///< 独立发送任务入口，1ms周期，优先级30。
    SCommands GetCommands() const; ///< 任务上下文调用，临界区复制，调用方检查valid。
    SStatistics GetStatistics() const;
    void SetFeedback(const SFeedback &feedback); ///< 任务上下文发布一份完整反馈。
private:
    void ReceiveFromISR_(DataBuffer<uint8_t> &data, size_t size);
    void ParseFrame_(uint8_t id, const uint8_t *payload, TickType_t now);
    void UpdateTimeouts_(TickType_t now);
    void SendCycle_(uint32_t cycle);
    CInfUART *uart_ = nullptr;
    SSettings settings_{};
    SCommands commands_{};
    SFeedback feedback_{};
    SStatistics statistics_{};
    communication::CFrameParser parser_;
    // StreamBuffer为单写单读：UART ISR写，接收任务读；不动态申请接收缓存。
    static constexpr size_t RX_BUFFER_SIZE = 512;
    uint8_t rxStorage_[RX_BUFFER_SIZE + 1]{}; ///< 静态环形缓冲需额外1字节区分空/满。
    StaticStreamBuffer_t rxControl_{};
    StreamBufferHandle_t rxStream_ = nullptr;
    volatile bool rxOverflow_ = false;
    bool triggerArmed_ = false; ///< 上电/超时后必须先收到请求低电平才能接受上升沿。
    bool receivedAny_ = false;
    TickType_t lastRx_ = 0, startedAt_ = 0;
    uint8_t sequence_ = 0;      ///< 成功提交帧的SEQ，下次从此处继续。
    uint8_t pendingTxMask_ = 0; ///< 待发类型位，不缓存旧payload；取最新反馈重新编码。
};

} // namespace my_engineer
#endif
