/** @file mod_communication.cpp
 * @brief USART10板间通信实现；无CRC，复用工程UART DMA与FreeRTOS。
 */
#include "mod_communication.hpp"
#include <cmath>

namespace my_engineer {
using namespace communication;
namespace {
constexpr TickType_t PERIOD = pdMS_TO_TICKS(1);
static_assert(PERIOD > 0 && configTICK_RATE_HZ == 1000, "Communication requires a 1ms tick");
void WaitNextCycle(TickType_t &wake) {
    // 超期后重置基准，防止最高优先级任务连续补跑而饿死其它任务。
    if (xTaskDelayUntil(&wake, PERIOD) == pdFALSE) {
        wake = xTaskGetTickCount();
        vTaskDelay(PERIOD);
        wake = xTaskGetTickCount();
    }
}
}

EAppStatus CCommunication::Init(CInfUART &uart, const SSettings &settings) {
    if (uart_ || uart.interfaceStatus != APP_OK) return APP_ERROR;
    settings_ = settings;
    rxStream_ = xStreamBufferCreateStatic(sizeof(rxStorage_), 1, rxStorage_, &rxControl_);
    if (!rxStream_) return APP_ERROR;
    uart_ = &uart;
    return uart.RegisterRxSaveDataCallback([this](DataBuffer<uint8_t> &data, size_t size) {
        ReceiveFromISR_(data, size);
    });
}

// 回调运行在串口/DMA中断：仅复制。
// 接收任务采用1ms轮询
void CCommunication::ReceiveFromISR_(DataBuffer<uint8_t> &data, size_t size) {
    size = std::min(size, data.size());
    const size_t copied = xStreamBufferSendFromISR(rxStream_, data.data(), size, nullptr);
    if (copied != size) {
        statistics_.rxDroppedBytes += uint32_t(size - copied);
        rxOverflow_ = true;
    }
}

CCommunication::SCommands CCommunication::GetCommands() const {
    // 只保护快照复制；业务处理放在临界区外，避免长时间屏蔽可调用RTOS的中断。
    taskENTER_CRITICAL();
    const auto copy = commands_;
    taskEXIT_CRITICAL();
    return copy;
}
CCommunication::SStatistics CCommunication::GetStatistics() const {
    taskENTER_CRITICAL();
    const auto copy = statistics_;
    taskEXIT_CRITICAL();
    return copy;
}
void CCommunication::SetFeedback(const SFeedback &feedback) {
    taskENTER_CRITICAL();
    feedback_ = feedback;
    taskEXIT_CRITICAL();
}

// 拆帧已确认长度与ID一致；本函数仅解析主板的四类输入包。
// 字段按线缆偏移读取，避免结构体填充与未对齐float访问造成跨编译器差异。
void CCommunication::ParseFrame_(uint8_t id, const uint8_t *p, TickType_t now) {
    if (id >= PKT_COUNT) { ++statistics_.rxIgnored; return; }
    taskENTER_CRITICAL();
    switch (id) {
    case PKT_CTRL_LAUNCHER: {
        auto &c = commands_.launcher;
        const bool previous = c.trigger_cmd;
        c.launcher_enable = p[1] & 1;
        c.trigger_cmd = (p[1] >> 1) & 1;
        c.feed_mode = (p[1] >> 2) & 1;
        // 一个DMA片段可能含多次0/1跳变，用边沿计数保留请求，避免最终电平覆盖事件。
        // 业务层仍需结合裁判许可、ready和自身状态决定是否执行单发。
        if (!c.trigger_cmd) triggerArmed_ = true;
        if (triggerArmed_ && !previous && c.trigger_cmd && c.launcher_enable && c.feed_mode)
            ++commands_.triggerEdges;
        break;
    }
    case PKT_GIMBAL_CTRL: {
        const float yaw = ReadFloat(p + 2), pitch = ReadFloat(p + 6);
        if (!std::isfinite(yaw) || !std::isfinite(pitch)) {
            commands_.valid[id] = false;
            commands_.gimbal.gimbal_enable = false;
            taskEXIT_CRITICAL();
            ++statistics_.rxIgnored;
            return;
        }
        commands_.gimbal.gimbal_enable = p[1] & 1;
        commands_.gimbal.ctrl_mode = EGimbalCtrlMode((p[1] >> 1) & 1);
        commands_.gimbal.yaw_rad = yaw; commands_.gimbal.pitch_rad = pitch;
        break;
    }
    case PKT_REFEREE_INFO:
        commands_.referee.remaining_heat = ReadU16(p + 1);
        commands_.referee.cooling_rate = ReadU16(p + 3);
        commands_.referee.allowed_shoot_count = p[5];
        commands_.referee.bullet_speed = ReadFloat(p + 6);
        break;
    case PKT_GRIPPER_CTRL:
        commands_.gripper.gripper_enable = p[1] & 1;
        commands_.gripper.grapple_ctrl_mode = EGripperCtrlMode((p[1] >> 1) & 3);
        break;
    default: break;
    }
    commands_.timestamp[id] = now;
    commands_.valid[id] = true;
    ++commands_.revision[id];
    receivedAny_ = true; lastRx_ = now;
    commands_.link = ELinkStatus::ONLINE;
    taskEXIT_CRITICAL();
    ++statistics_.rxFrames;
}

// 各包分别判断新鲜度，不能用某个持续到来的包替其它包续期。
// 时间差使用无符号tick减法，支持系统tick自然回绕。
void CCommunication::UpdateTimeouts_(TickType_t now) {
    taskENTER_CRITICAL();
    for (size_t i = 0; i < PKT_COUNT; ++i) {
        const TickType_t timeout = i == PKT_REFEREE_INFO ? settings_.refereeTimeout : settings_.controlTimeout;
        if (commands_.valid[i] && TickType_t(now - commands_.timestamp[i]) >= timeout)
            commands_.valid[i] = false;
    }
    if ((receivedAny_ && TickType_t(now - lastRx_) >= settings_.linkTimeout) ||
        (!receivedAny_ && TickType_t(now - startedAt_) >= settings_.linkTimeout))
        commands_.link = ELinkStatus::OFFLINE;
    if (!commands_.valid[0]) {
        commands_.launcher = {}; triggerArmed_ = false;
    }
    if (!commands_.valid[1]) commands_.gimbal.gimbal_enable = false;
    if (!commands_.valid[2]) commands_.referee = {};
    if (!commands_.valid[3]) commands_.gripper = {};
    taskEXIT_CRITICAL();
}

void CCommunication::ReceiveTask() {
    TickType_t wake = xTaskGetTickCount();
    startedAt_ = wake;
    // 先由最高优先级接收任务启动双向DMA，发送任务随后才允许提交数据。
    if (uart_->StartTransfer() != APP_OK) uart_->interfaceStatus = APP_ERROR;
    for (;;) {
        if (uart_->interfaceStatus == APP_ERROR) {
            // 复用驱动Heartbeat恢复接口，同时清除半帧与旧命令，等待新包。
            taskENTER_CRITICAL();
            xStreamBufferReset(rxStream_); parser_.Reset(); rxOverflow_ = false;
            for (auto &valid : commands_.valid) valid = false;
            commands_.launcher = {}; commands_.gimbal.gimbal_enable = false;
            commands_.referee = {}; commands_.gripper = {}; triggerArmed_ = false;
            commands_.link = ELinkStatus::OFFLINE;
            taskEXIT_CRITICAL();
            uart_->Heartbeat();
            ++statistics_.uartRestarts;
        }
        if (rxOverflow_) {
            // 环形缓冲丢过字节后边界不可信，舍弃本批，下一次从SOF重新同步。
            taskENTER_CRITICAL();
            xStreamBufferReset(rxStream_); parser_.Reset(); rxOverflow_ = false;
            for (auto &valid : commands_.valid) valid = false;
            commands_.launcher = {}; commands_.gimbal.gimbal_enable = false;
            commands_.referee = {}; commands_.gripper = {}; triggerArmed_ = false;
            taskEXIT_CRITICAL();
        }
        UpdateTimeouts_(xTaskGetTickCount());
        uint8_t data[128];
        // 每周期最多处理一整个接收缓冲，限定最高优先级任务的执行量。
        size_t budget = RX_BUFFER_SIZE;
        while (budget) {
            const size_t n = xStreamBufferReceive(rxStream_, data, std::min(budget, sizeof(data)), 0);
            if (!n) break;
            const TickType_t now = xTaskGetTickCount();
            for (size_t i = 0; i < n; ++i)
                parser_.Push(data[i], [this, now](uint8_t id, uint8_t, const uint8_t *p, size_t) {
                    ParseFrame_(id, p, now);
                });
            budget -= n;
        }
        statistics_.rxInvalidHeaders = parser_.invalidHeaders;
        UpdateTimeouts_(xTaskGetTickCount());
        WaitNextCycle(wake);
    }
}

void CCommunication::SendCycle_(uint32_t cycle) {
    const uint8_t due = TxDueMask(cycle);
    // 只合并包类型：例如DMA每4ms空闲一次，也不能让奇数相位FE永久饥饿。
    pendingTxMask_ |= due;
    for (size_t i = 0; i < 4; ++i) if (due & (1U << i)) ++statistics_.txDue[i];
    // 忙时只记待发包类型并丢弃旧采样；空闲时重新取最新值，避免相位锁定饿死某类包。
    if (!uart_->IsTxIdle()) {
        for (size_t i = 0; i < 4; ++i) if (due & (1U << i)) ++statistics_.txBusyDropped[i];
        return;
    }
    taskENTER_CRITICAL();
    const auto feedback = feedback_;
    const auto commands = commands_;
    taskEXIT_CRITICAL();
    const uint8_t sending = pendingTxMask_;
    // 最坏FC18B + FD14B + FB14B + FE14B = 60B，小于现有128B DMA单缓冲。
    // 同一批只提交一次DMA，FC始终排在最前面。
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
            for (size_t j = 0; j < 4; ++j) payload[1] |= uint8_t(commands.valid[j]) << j;
            payload[2] = uint8_t(commands.link);
            break;
        default: break;
        }
        size += EncodeFrame(ids[i], seq++, payload, batch + size, sizeof(batch) - size);
    }
    if (uart_->Transmit(batch, size) != APP_OK) { ++statistics_.txErrors; return; }
    // 提交成功才消耗序号和待发标记；HAL失败由接收任务恢复接口。
    sequence_ = seq;
    pendingTxMask_ &= uint8_t(~sending);
    for (size_t i = 0; i < 4; ++i) if (sending & (1U << i)) ++statistics_.txSubmitted[i];
}

void CCommunication::TransmitTask() {
    TickType_t wake = xTaskGetTickCount();
    const TickType_t epoch = wake;
    for (;;) {
        SendCycle_(uint32_t(xTaskGetTickCount() - epoch));
        WaitNextCycle(wake);
    }
}
} // namespace my_engineer
