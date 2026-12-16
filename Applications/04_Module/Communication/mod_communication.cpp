/** @file mod_communication.cpp
 * @brief 现有UART DMA之上的协议传输，业务状态与任务调度位于05_System。
 */
#include "Communication/mod_communication.hpp"

namespace my_engineer {
using namespace communication;
EAppStatus CCommunication::Init(CInfUART &uart) {
    if (uart_ || uart.interfaceStatus != APP_OK) return APP_ERROR;
    rxStream_ = xStreamBufferCreateStatic(sizeof(rxStorage_), 1, rxStorage_, &rxControl_);
    if (!rxStream_) return APP_ERROR;
    uart_ = &uart;
    return uart.RegisterRxSaveDataCallback([this](DataBuffer<uint8_t> &data, size_t size) {
        ReceiveFromISR_(data, size);
    });
}
EAppStatus CCommunication::SetCallbacks(const PacketCallback &packet, const ResetCallback &reset) {
    if (!uart_ || uart_->interfaceStatus != APP_OK || !packet || !reset) return APP_ERROR;
    packetCallback_ = packet;
    resetCallback_ = reset;
    return APP_OK;
}
void CCommunication::ReceiveFromISR_(DataBuffer<uint8_t> &data, size_t size) {
    // ISR只复制已收字节。StreamBuffer单写者为UART ISR，单读者为接收任务。
    size = std::min(size, data.size());
    const size_t copied = xStreamBufferSendFromISR(rxStream_, data.data(), size, nullptr);
    if (copied != size) {
        statistics_.rxDroppedBytes += uint32_t(size - copied);
        rxOverflow_ = true;
    }
}
CCommunication::SStatistics CCommunication::GetStatistics() const {
    taskENTER_CRITICAL();
    const auto copy = statistics_;
    taskEXIT_CRITICAL();
    return copy;
}
EAppStatus CCommunication::StartReceive() {
    if (!uart_ || !packetCallback_ || !resetCallback_) return APP_ERROR;
    if (uart_->StartTransfer() != APP_OK) {
        uart_->interfaceStatus = APP_ERROR;
        return APP_ERROR;
    }
    return APP_OK;
}
void CCommunication::ResetReceive_(bool linkOffline) {
    // 清除半帧及已丢字节的缓存，然后通知系统层撤销旧命令有效性。
    taskENTER_CRITICAL();
    xStreamBufferReset(rxStream_);
    parser_.Reset();
    rxOverflow_ = false;
    taskEXIT_CRITICAL();
    if (resetCallback_) resetCallback_(linkOffline);
}
void CCommunication::ReceiveOnce() {
    if (!uart_) return;
    if (uart_->interfaceStatus == APP_ERROR) {
        ResetReceive_(true);
        uart_->Heartbeat(); // 复用现有驱动恢复UART，系统层处理失链业务。
        ++statistics_.uartRestarts;
    }
    if (rxOverflow_) ResetReceive_(false);
    uint8_t data[128];
    size_t budget = RX_BUFFER_SIZE; // 处理量有上界，避免最高优先级任务持续占用CPU。
    while (budget) {
        const size_t n = xStreamBufferReceive(rxStream_, data, std::min(budget, sizeof(data)), 0);
        if (!n) break;
        const TickType_t now = xTaskGetTickCount();
        for (size_t i = 0; i < n; ++i)
            parser_.Push(data[i], [this, now](uint8_t id, uint8_t, const uint8_t *p, size_t) {
                DecodePacket_(id, p, now);
            });
        budget -= n;
    }
    statistics_.rxInvalidHeaders = parser_.invalidHeaders;
}
void CCommunication::DecodePacket_(uint8_t id, const uint8_t *p, TickType_t now) {
    SReceivedPacket packet{};
    packet.packetID = id;
    // 长度/帧ID已由拆帧器确认，此处只做字段解码，不判断使能、动作或包有效期。
    switch (id) {
    case PKT_CTRL_LAUNCHER:
        packet.launcher.launcher_enable = p[1] & 1;
        packet.launcher.trigger_cmd = (p[1] >> 1) & 1;
        packet.launcher.feed_mode = (p[1] >> 2) & 1;
        break;
    case PKT_GIMBAL_CTRL:
        packet.gimbal.gimbal_enable = p[1] & 1;
        packet.gimbal.ctrl_mode = EGimbalCtrlMode((p[1] >> 1) & 1);
        packet.gimbal.yaw_rad = ReadFloat(p + 2);
        packet.gimbal.pitch_rad = ReadFloat(p + 6);
        break;
    case PKT_REFEREE_INFO:
        packet.referee.remaining_heat = ReadU16(p + 1);
        packet.referee.cooling_rate = ReadU16(p + 3);
        packet.referee.allowed_shoot_count = p[5];
        packet.referee.bullet_speed = ReadFloat(p + 6);
        break;
    case PKT_GRIPPER_CTRL:
        packet.gripper.gripper_enable = p[1] & 1;
        packet.gripper.grapple_ctrl_mode = EGripperCtrlMode((p[1] >> 1) & 3);
        break;
    default:
        ++statistics_.rxIgnored;
        return;
    }
    ++statistics_.rxFrames;
    // 每个完整包都通知System，粘包中的0/1边沿不会被最终快照覆盖。
    if (packetCallback_) packetCallback_(packet, now);
}
bool CCommunication::IsTxIdle() const {
    return uart_ && uart_->IsTxIdle();
}
EAppStatus CCommunication::TransmitFeedback(const SFeedback &feedback, uint8_t mask) {
    if (!uart_ || !mask || (mask & 0xF0)) return APP_ERROR;
    if (!IsTxIdle()) return APP_BUSY;
    const uint8_t sending = mask;
    // 线缆布局固定，FC在前。是否到发送时刻、哪些包待发均由System决定。
    uint8_t batch[60]{}, payload[MAX_PAYLOAD_SIZE]{};
    size_t size = 0;
    const uint8_t ids[4] = {PKT_FEEDBACK_GIMBAL, PKT_FEEDBACK_LAUNCHER,
                            PKT_FEEDBACK_GRIPPER, PKT_FEEDBACK};
    uint8_t seq = sequence_;
    for (size_t i = 0; i < 4; ++i) {
        if (!(sending & (1U << i))) continue;
        std::memset(payload, 0, sizeof(payload));
        payload[0] = ids[i];
        switch (ids[i]) {
        case PKT_FEEDBACK_GIMBAL: {
            const auto &f = feedback.gimbal;
            payload[1] = (f.yaw_online & 3) | ((f.pitch_online & 3) << 2) | ((f.gimbal_motor_online & 3) << 4);
            payload[2] = uint8_t(f.gimbal_enable_status) | ((uint8_t(f.ctrl_mode_status) & 1) << 1);
            WriteFloat(payload + 3, f.yaw_rad); WriteFloat(payload + 7, f.pitch_rad);
            break;
        }
        case PKT_FEEDBACK_LAUNCHER: {
            const auto &f = feedback.launcher;
            payload[1] = (f.launcher_state & 3) | (uint8_t(f.ready_to_fire) << 2);
            payload[2] = (f.fric1_heartbeat & 3) | ((f.fric2_heartbeat & 3) << 2) | ((f.feed_heartbeat & 3) << 4);
            payload[3] = f.fault_code;
            break;
        }
        case PKT_FEEDBACK_GRIPPER:
            payload[1] = (feedback.gripper.gripper_online & 3) |
                         ((uint8_t(feedback.gripper.gripper_state) & 3) << 2);
            break; // byte2旧重复状态字段保留为0。
        case PKT_FEEDBACK:
            payload[1] = feedback.receivedMask & 0x0F;
            payload[2] = uint8_t(feedback.link);
            break;
        default: break;
        }
        size += EncodeFrame(ids[i], seq++, payload, batch + size, sizeof(batch) - size);
    }
    if (uart_->Transmit(batch, size) != APP_OK) {
        ++statistics_.txErrors;
        return APP_ERROR;
    }
    sequence_ = seq; // 只有DMA提交成功才消耗序号，不把失败提交计入线上包数。
    return APP_OK;
}
} // namespace my_engineer
