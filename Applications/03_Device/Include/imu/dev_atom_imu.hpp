/** @file dev_atom_imu.hpp @brief ATOM UART7标准64B帧接收；只发布原始融合姿态，不处理云台许可。 */
#pragma once
#include "dev_common.hpp"
#include "inf_uart.hpp"
#include "stream_buffer.h"
namespace my_engineer {
class CDevAtomImu : public CDevBase {
public:
    struct SFeedback {
        float quaternion[4] = {1,0,0,0}; ///< w/x/y/z，传感器坐标到姿态坐标的单位四元数。
        float gyroRadS[3]{}; ///< 传感器原始三轴角速度rad/s，安装映射在云台模块执行。
        float accel[3]{}; ///< 原始三轴加速度，保留用于观察，不参与本板重复姿态融合。
        float eulerRad[3]{}; ///< 串口原始roll/pitch/yaw，仅观察；控制使用四元数。
        uint64_t sourceUs = 0, syncUs = 0; ///< 40位源采样/同步时间us；不与HAL毫秒时钟直接相减。
        uint32_t receivedMs = 0, sequence = 0, generation = 0; ///< 本地新帧时刻、不同源时间戳序号、源时钟重启计数。
        bool valid = false; ///< 至少一份CRC及数值有效的新采样已发布。
    };
    struct SStatistics {
        uint32_t frames = 0, crcErrors = 0, invalidValues = 0, duplicates = 0;
        uint32_t droppedBytes = 0, uartRestarts = 0, uartErrorEvents=0, overflowEvents=0;
    } statistics;
    /** @brief 保存设备标识；实际UART绑定由Bind完成；参数为空或ID非法返回APP_ERROR，不启动接收。 */
    EAppStatus InitDevice(const SDevInitParam_Base *p) override;
    /** @brief 注册设备并绑定UART7/ISR字节搬运回调；只初始化静态流缓存，不启动DMA。 */
    EAppStatus Bind(CInfUART &uart);
    /** @brief 在云台任务首次运行时启动UART7 DMA；成功返回APP_OK，失败标记接口错误供后续恢复。 */
    EAppStatus StartDevice() override;
    /** @brief 单次有界解析缓存，复用UART恢复并按接收年龄发布状态；由云台任务每1ms调用。 */
    void Poll();
    /** @brief 读取最近一次融合数据副本；调用者仍需检查本地年龄和源时间戳是否持续更新。 */
    SFeedback GetFeedback() const;
private:
    static constexpr size_t ChunkBytes = 64, ChunkCapacity = 16;
    struct SChunk { uint32_t receivedMs=0; uint16_t size=0; uint8_t bytes[ChunkBytes]{}; };
    uint8_t storage_[ChunkCapacity*sizeof(SChunk)+1]{}, frame_[64]{};
    uint32_t frameArrivalMs_=0; ///< 完整帧最后一个字节的真实DMA交付时刻，解析延迟不能刷新它。
    StaticStreamBuffer_t streamControl_{};
    StreamBufferHandle_t stream_ = nullptr;
    size_t used_ = 0;
    volatile bool overflow_ = false;
    bool uartErrorSeen_=false;
    bool sourceSeen_ = false; ///< 独立记录已收源时钟，不以可回绕的sequence==0作为首帧标志。
    CInfUART *uart_ = nullptr;
    SFeedback feedback_{};
    /** @brief UART ISR只复制有效字节至静态单写者流；溢出计数并通知任务丢弃半帧，ISR内不分配内存。 */
    void SaveFromISR(DataBuffer<uint8_t> &data, size_t n);
    /** @brief 将一个字节加入固定帧缓存；CRC错误滑动一字节重同步，完整有效结构交给Decode。 */
    void Push(uint8_t byte);
    /** @brief 解码已通过CRC的64B帧，检查有限值及四元数模长；重复源时间戳不刷新有效时间。 */
    void Decode();
    /** @brief 清半帧和未消费字节并撤销有效位；保留源时钟基准，防止串口恢复后旧采样冒充新值。 */
    void ResetStream();
};
} // namespace my_engineer
