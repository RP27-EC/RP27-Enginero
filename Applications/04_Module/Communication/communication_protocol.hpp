/**
 * @file communication_protocol.hpp
 * @brief 云台副板板间协议：包定义、串口封装和字节流拆帧。
 * @details 主板发送0x00~0x03，副板发送0xFB~0xFE，统一经USART10全双工传输。
 *          当前版本不包含CRC8/CRC16；帧头、长度和包ID用于识别边界。
 */
#ifndef COMMUNICATION_PROTOCOL_HPP
#define COMMUNICATION_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace my_engineer { namespace communication {

// 控制与反馈方向固定；PKT_COUNT仅表示控制包数量，不在线缆上传输。
enum EPacketID : uint8_t {
    PKT_CTRL_LAUNCHER = 0, PKT_GIMBAL_CTRL = 1,
    PKT_REFEREE_INFO = 2, PKT_GRIPPER_CTRL = 3, PKT_COUNT = 4,
    PKT_FEEDBACK_GRIPPER = 0xFB, PKT_FEEDBACK_GIMBAL = 0xFC,
    PKT_FEEDBACK_LAUNCHER = 0xFD, PKT_FEEDBACK = 0xFE,
};
enum class EGimbalCtrlMode : uint8_t { MECHANICAL = 0, GYRO = 1 };
// 勾爪CLIMBING由业务状态机自行进入，控制值3暂保留。
enum class EGripperCtrlMode : uint8_t { NONE = 0, WAIT = 1, FIND_STEP = 2, RESERVED = 3 };
enum class EGripperState : uint8_t { WAIT = 0, FIND_STEP = 1, CLIMBING = 2 };
enum class ELinkStatus : uint8_t { RESET = 0, OFFLINE = 1, ONLINE = 2 };

// 内存接口不直接作为线缆布局；字节序和位域在编解码时明确指定。
/** @brief 0x00：发射控制。使能、请求上升沿、停止/单发分别占byte1的bit0/1/2。 */
struct SLauncherCtrlPack {
    bool launcher_enable = false; ///< 总使能，false时业务模块应停止发射。
    bool trigger_cmd = false;     ///< 单发请求电平，通信层累计有效上升沿。
    bool feed_mode = false;       ///< false停止，true单发。
};
/** @brief 0x01：云台双轴目标；yaw/pitch为rad，在线缆payload偏移2/6。 */
struct SGimbalDualCtrlPack {
    bool gimbal_enable = false;
    EGimbalCtrlMode ctrl_mode = EGimbalCtrlMode::MECHANICAL;
    float yaw_rad = 0, pitch_rad = 0; ///< 主板计算后的目标角度，单位rad。
};
/** @brief 0x02：裁判信息；完整字段共10字节，热量单位沿用裁判系统。 */
struct SRefereeInfoPack {
    uint16_t remaining_heat = 0, cooling_rate = 0;
    uint8_t allowed_shoot_count = 0;
    float bullet_speed = 0; ///< 裁判系统弹速原值，单位m/s。
};
/** @brief 0x03：勾爪使能与模式；byte1的bit0/bit1~2。 */
struct SGripperCtrlPack {
    bool gripper_enable = false;
    EGripperCtrlMode grapple_ctrl_mode = EGripperCtrlMode::NONE;
};
/**
 * @brief 0xFC：云台反馈，payload共12字节。
 * @details 三组在线位各占2bit；业务层填写0离线/1在线。
 *          图传电机有两台时，由业务层汇总为gimbal_motor_online。
 *          反馈角度应与当前控制模式一致，通信层不自行换算电机编码器。
 */
struct SGimbalDualFeedbackPack {
    uint8_t yaw_online = 0, pitch_online = 0, gimbal_motor_online = 0;
    bool gimbal_enable_status = false;
    EGimbalCtrlMode ctrl_mode_status = EGimbalCtrlMode::MECHANICAL;
    float yaw_rad = 0, pitch_rad = 0;
};
/** @brief 0xFD：发射反馈；fric1对应左摩擦轮，fric2对应右摩擦轮。 */
struct SLauncherFeedbackPack {
    uint8_t launcher_state = 0;
    bool ready_to_fire = false;
    uint8_t fric1_heartbeat = 0, fric2_heartbeat = 0, feed_heartbeat = 0;
    uint8_t fault_code = 2; ///< 0正常/1堵转/2离线；业务反馈尚未接入时默认离线。
};
/** @brief 0xFB：勾爪反馈；两台勾爪电机由业务层汇总在线状态。 */
struct SGripperFeedbackPack {
    uint8_t gripper_online = 0;
    EGripperState gripper_state = EGripperState::WAIT;
};

constexpr uint8_t SOF = 0xA5;
constexpr size_t HEADER_SIZE = 6, MAX_PAYLOAD_SIZE = 12, MAX_FRAME_SIZE = 18;
static_assert(sizeof(float) == 4, "Protocol requires 32-bit float");
// 返回payload总长，包含第0字节包ID；未知ID返回0。
inline size_t PayloadSize(uint16_t id) {
    switch (id) {
    case PKT_GIMBAL_CTRL: case PKT_FEEDBACK_GIMBAL: return 12;
    case PKT_REFEREE_INFO: return 10; // 原文 8B 与字段之和冲突，按完整字段 10B。
    case PKT_CTRL_LAUNCHER: case PKT_GRIPPER_CTRL:
    case PKT_FEEDBACK_GRIPPER: case PKT_FEEDBACK_LAUNCHER: case PKT_FEEDBACK: return 8;
    default: return 0;
    }
}
inline uint16_t ReadU16(const uint8_t *p) { return uint16_t(p[0]) | (uint16_t(p[1]) << 8); }
inline float ReadFloat(const uint8_t *p) { float f; std::memcpy(&f, p, sizeof(f)); return f; }
inline void WriteFloat(uint8_t *p, float f) { std::memcpy(p, &f, sizeof(f)); }

/**
 * @brief 编码一帧；返回总字节数，参数/容量不满足时返回0。
 * @details [0]SOF=0xA5，[1:2]payload长度小端，[3]SEQ，[4:5]命令ID小端，
 *          [6...]payload（第一个字节再次包含包ID）。SEQ按帧递增并自然回绕。
 *          例如0xFC：6字节外壳+12字节payload=18字节，不附加CRC。
 */
inline size_t EncodeFrame(uint8_t id, uint8_t seq, const uint8_t *payload,
                          uint8_t *out, size_t capacity) {
    const size_t n = PayloadSize(id);
    if (!n || !payload || !out || capacity < HEADER_SIZE + n || payload[0] != id) return 0;
    out[0] = SOF; out[1] = uint8_t(n); out[2] = 0; out[3] = seq;
    out[4] = id; out[5] = 0;
    std::memcpy(out + HEADER_SIZE, payload, n);
    return HEADER_SIZE + n;
}

/**
 * @brief 固定容量流式拆帧，不分配堆内存，可连续输入DMA片段。
 * @details 帧可能跨多次Push；粘包也逐帧回调。长度/ID异常时只丢弃一个字节，
 *          继续在已缓存数据中寻找0xA5。回调payload指针仅在回调执行期间有效。
 *          当前无CRC，结构匹配不能识别payload内容的传输翻转。
 */
class CFrameParser {
public:
    void Reset() { used_ = 0; }
    template<class Callback> void Push(uint8_t byte, Callback onFrame) {
        if (!used_ && byte != SOF) return;
        buffer_[used_++] = byte;
        while (used_) {
            if (buffer_[0] != SOF) { DropByte_(); continue; }
            if (used_ < 3) return;
            const size_t n = ReadU16(buffer_ + 1);
            if (n != 8 && n != 10 && n != 12) { ++invalidHeaders; DropByte_(); continue; }
            if (used_ < HEADER_SIZE) return;
            const uint16_t id = ReadU16(buffer_ + 4);
            if (n != PayloadSize(id)) { ++invalidHeaders; DropByte_(); continue; }
            if (used_ >= HEADER_SIZE + 1 && buffer_[HEADER_SIZE] != id) {
                ++invalidHeaders; DropByte_(); continue;
            }
            if (used_ < HEADER_SIZE + n) return;
            onFrame(uint8_t(id), buffer_[3], buffer_ + HEADER_SIZE, n);
            const size_t consumed = HEADER_SIZE + n;
            used_ -= consumed;
            std::memmove(buffer_, buffer_ + consumed, used_);
        }
    }
    uint32_t invalidHeaders = 0; ///< 长度、命令ID或payload包ID不匹配次数。
private:
    void DropByte_() { --used_; std::memmove(buffer_, buffer_ + 1, used_); }
    uint8_t buffer_[MAX_FRAME_SIZE]{};
    size_t used_ = 0;
};

// cycle以1ms为单位：FC每次产生发送请求，FD/FB偶数次，FE奇数次。
// 返回bit0~3对应FC/FD/FB/FE；逻辑频率1000/500/500/500Hz。
// 这是分频请求频率，实际提交和线缆频率受115200带宽及DMA忙状态限制。
inline uint8_t TxDueMask(uint32_t cycle) { return (cycle & 1U) ? 0x09 : 0x07; }

} } // namespace my_engineer::communication
#endif
