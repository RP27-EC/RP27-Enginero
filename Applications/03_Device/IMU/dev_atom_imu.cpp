/** @file dev_atom_imu.cpp @brief UART7 ATOM帧解码：0xA5、40位时间、姿态/角速度、CRC8。 */
#include "imu/dev_atom_imu.hpp"
#include "Configuration.hpp"
#include "algo_crc.hpp"
#include <cmath>
#include <cstring>
namespace my_engineer {
/** @brief 保存设备标识；实际UART绑定由Bind完成；参数为空或ID非法返回APP_ERROR，不启动接收。 */
EAppStatus CDevAtomImu::InitDevice(const SDevInitParam_Base *p) {
    if (!p || p->deviceID == EDeviceID::DEV_NULL || deviceStatus != APP_RESET) return APP_ERROR;
    deviceID = p->deviceID; deviceType = EDevType::DEV_MEMS;
    if (RegisterDevice_() != APP_OK) return APP_ERROR;
    deviceStatus = APP_OK; return APP_OK;
}
/** @brief 注册设备并绑定UART7/ISR字节搬运回调；只初始化静态流缓存，不启动DMA。 */
EAppStatus CDevAtomImu::Bind(CInfUART &uart) {
    if (uart_ || uart.interfaceStatus != APP_OK) return APP_ERROR;
    SDevInitParam_Base p{}; p.deviceID = EDeviceID::DEV_ATOM_IMU;
    if (InitDevice(&p) != APP_OK) return APP_ERROR;
    stream_ = xStreamBufferCreateStatic(sizeof(storage_),1,storage_,&streamControl_);
    if (!stream_) return APP_ERROR;
    uart_ = &uart;
    return uart.RegisterRxSaveDataCallback([this](DataBuffer<uint8_t> &b,size_t n){ SaveFromISR(b,n); });
}
/** @brief 在云台任务首次运行时启动UART7 DMA；成功返回APP_OK，失败标记接口错误供后续恢复。 */
EAppStatus CDevAtomImu::StartDevice() {
    if (!uart_) return APP_ERROR;
    if (uart_->StartTransfer() != APP_OK) { uart_->interfaceStatus = APP_ERROR; return APP_ERROR; }
    return APP_OK;
}
/** @brief UART ISR只复制有效字节至静态单写者流；溢出计数并通知任务丢弃半帧，ISR内不分配内存。 */
void CDevAtomImu::SaveFromISR(DataBuffer<uint8_t> &data, size_t n) {
    n = std::min(n,data.size());
    size_t offset=0;
    while(offset<n) {
        SChunk chunk{};chunk.receivedMs=HAL_GetTick();chunk.size=uint16_t(std::min(n-offset,ChunkBytes));
        std::copy_n(data.data()+offset,chunk.size,chunk.bytes);
        const size_t copied=xStreamBufferSendFromISR(stream_,&chunk,sizeof(chunk),nullptr);
        if(copied!=sizeof(chunk)){statistics.droppedBytes+=uint32_t(n-offset);if(!overflow_)++statistics.overflowEvents;overflow_=true;break;}
        offset+=chunk.size;
    }
}
/** @brief 清半帧和未消费字节并撤销有效位；保留源时钟基准，防止串口恢复后旧采样冒充新值。 */
void CDevAtomImu::ResetStream() {
    taskENTER_CRITICAL(); xStreamBufferReset(stream_); overflow_=false;
    used_=0; feedback_.valid=false; taskEXIT_CRITICAL();
}
/** @brief 读取最近一次融合数据副本；调用者仍需检查本地年龄和源时间戳是否持续更新。 */
CDevAtomImu::SFeedback CDevAtomImu::GetFeedback() const {
    taskENTER_CRITICAL(); const auto copy=feedback_; taskEXIT_CRITICAL(); return copy;
}
/** @brief 单次有界解析缓存，复用UART恢复并按接收年龄发布状态；由云台任务每1ms调用。 */
void CDevAtomImu::Poll() {
    if (!uart_) return;
    if (uart_->interfaceStatus==APP_ERROR) {
        if(!uartErrorSeen_)++statistics.uartErrorEvents;
        uartErrorSeen_=true;
        ResetStream(); uart_->Heartbeat(); ++statistics.uartRestarts;
    }
    if(uart_->interfaceStatus!=APP_ERROR)uartErrorSeen_=false;
    if (overflow_) ResetStream();
    size_t budget=ChunkCapacity;
    while(budget--) {
        SChunk chunk{};const size_t n=xStreamBufferReceive(stream_,&chunk,sizeof(chunk),0);
        if(!n)break;
        if(overflow_||n!=sizeof(chunk)||chunk.size>ChunkBytes){ResetStream();break;}
        frameArrivalMs_=chunk.receivedMs;
        for(size_t i=0;i<chunk.size;++i)Push(chunk.bytes[i]);
    }
}
/** @brief 将一个字节加入固定帧缓存；CRC错误滑动一字节重同步，完整有效结构交给Decode。 */
void CDevAtomImu::Push(uint8_t byte) {
    if (!used_ && byte!=0xA5) return;
    frame_[used_++]=byte;
    if (used_<sizeof(frame_)) return;
    if (CCrcValidator::Crc8Calculate(frame_,63)==frame_[63]) { Decode(); used_=0; return; }
    ++statistics.crcErrors;
    // 完整结构错误后仅跳过当前帧头，保留后面的候选帧头以支持任意拆包。
    size_t next=1; while(next<used_ && frame_[next]!=0xA5) ++next;
    used_-=next; std::memmove(frame_,frame_+next,used_);
}
/** @brief 解码已通过CRC的64B帧，检查有限值及四元数模长；重复源时间戳不刷新有效时间。 */
void CDevAtomImu::Decode() {
    SFeedback f{};
    for(unsigned i=0;i<5;++i) { f.sourceUs|=uint64_t(frame_[1+i])<<(8*i); f.syncUs|=uint64_t(frame_[6+i])<<(8*i); }
    std::memcpy(f.quaternion,frame_+11,16); std::memcpy(f.gyroRadS,frame_+27,12);
    std::memcpy(f.accel,frame_+39,12); std::memcpy(f.eulerRad,frame_+51,12);
    float norm=0; bool finite=true;
    for(float q:f.quaternion) { norm+=q*q; finite=finite&&std::isfinite(q); }
    for(float v:f.gyroRadS) finite=finite&&std::isfinite(v);
    for(float v:f.accel) finite=finite&&std::isfinite(v);
    for(float v:f.eulerRad) finite=finite&&std::isfinite(v);
    if (!finite || norm<0.5f || norm>1.5f) { ++statistics.invalidValues; return; }
    if (sourceSeen_ && f.sourceUs==feedback_.sourceUs) { ++statistics.duplicates; return; }
    f.generation=feedback_.generation;
    if (sourceSeen_ && ((f.sourceUs-feedback_.sourceUs)&0xffffffffffULL)>0x7fffffffffULL) ++f.generation;
    f.receivedMs=frameArrivalMs_; f.sequence=feedback_.sequence+1; f.valid=true; sourceSeen_=true;
    taskENTER_CRITICAL(); feedback_=f; taskEXIT_CRITICAL(); ++statistics.frames;
}
} // namespace my_engineer
