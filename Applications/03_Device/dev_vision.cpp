/******************************************************************************
 * @brief        
 * 
 * @file         dev_vision.cpp
 * @author       Fish_Joe (2328339747@qq.com)
 * @version      V1.0
 * @date         2025-03-13
 * 
 * @copyright    Copyright (c) 2025
 * 
 ******************************************************************************/

#include "dev_vision.hpp"

namespace my_engineer {

/**
 * @brief 初始化视觉设备
 * 
 * @param param 
 * @return EAppStatus 
 */
EAppStatus CDevVision::InitDevice(const SDevInitParam_Base *pStructInitParam)
{
    if (pStructInitParam == nullptr)return APP_ERROR;

    if (pStructInitParam->deviceID == EDeviceID::DEV_NULL)return APP_ERROR;

    const auto& visionParam = *static_cast<const SDevInitParam_Vision*>(pStructInitParam);

    deviceID = visionParam.deviceID;

    usbInterface_ = static_cast<CInfUSB_CDC*>(InterfaceIDMap.at(visionParam.interfaceID));

    // 创建原始字节流缓冲区
    rxStream_ = xStreamBufferCreateStatic(sizeof(rxStorage_), 1, rxStorage_, &rxControl_);

    // 创建解析结果队列
    eventQueue_ = xQueueCreateStatic(EVENT_COUNT, sizeof(SRxEvent), eventStorage_, &eventControl_);

    if (!rxStream_ || !eventQueue_)return APP_ERROR;

    // 注册USB接收回调
    auto callback = [this](uint8_t* buffer, size_t len){
        if (!buffer || len == 0)return;

        BaseType_t wake = pdFALSE;

        size_t saved = xStreamBufferSendFromISR(rxStream_, buffer, len, &wake);

        if (saved != len)rxOverflow_.store(true);

        portYIELD_FROM_ISR(wake);
    };

    if (usbInterface_->RegisterRxSaveDataCallback(callback) != APP_OK)return APP_ERROR;

    if (RegisterDevice_() != APP_OK)return APP_ERROR;

    deviceStatus = APP_OK;

    visionStatus = EVisionStatus::OFFLINE;

    return APP_OK;
}

/**
 * @brief 发送数据
 * 
 * @param buffer 
 * @param len 
 * @return EAppStatus 
 */
EAppStatus CDevVision::SendPackage(EPackageID cmdID, const void* payload, uint16_t dataLen)
{
    if (deviceStatus == APP_RESET || !usbInterface_)
        return APP_ERROR;

    if (dataLen > 0 && payload == nullptr)
        return APP_ERROR;

    // 检查指令对应的数据长度
    uint16_t expectedLen = 0;

    switch (cmdID)
    {
        case ID_STEP_APPROACH:
        case ID_STEP_INSERT:
        case ID_STEP_SHIFT:
        case ID_STEP_ROT_P:
        case ID_STEP_ROT_Q:
        case ID_STEP_ABORT:
            expectedLen = 0;
            break;

        case ID_PLAN_FEEDBACK:
            expectedLen = 26;
            break;

        case ID_PLAN_REQ:
        case ID_DELTA_REQ:
            expectedLen = 24;
            break;

        case ID_ARC_REQ:
            expectedLen = 28;
            break;

        default:
            return APP_ERROR;
    }

    if (dataLen != expectedLen)
        return APP_ERROR;

    // 获取本次发送缓冲区
    uint8_t* tx = txBuffer_[txIndex_];

    // 构造帧头
    SPkgHeader header{};

    header.seq = txSeq_;
    header.dataLen = dataLen;
    header.cmdID = cmdID;

    // 写入帧头
    std::memcpy(tx, &header, sizeof(header));

    // 写入载荷
    if (dataLen > 0)
    {
        std::memcpy(tx + sizeof(header), payload, dataLen);
    }

    // 计算CRC16
    const uint16_t crcLen = sizeof(header) + dataLen;

    const uint16_t crc = CCrcValidator::Crc16Calculate(tx, crcLen);

    // CRC低字节先发送
    tx[crcLen] = crc & 0xFF;
    tx[crcLen + 1] = (crc >> 8) & 0xFF;

    // USB CDC发送
    EAppStatus result = usbInterface_->Transmit(tx, crcLen + 2);

    // 成功提交后再切换缓冲区
    if (result == APP_OK)
    {
        txSeq_++;
        txIndex_ ^= 1;
    }
    return result;
}

/**
 * @
 *
 */
EAppStatus CDevVision::SendFeedback(uint16_t idx, const float (&joints)[6])
{
  SJointData data{};
  
  data.idx = idx;
  
  std::memcpy(data.joints, joints, sizeof(joints));
  
  return SendPackage(ID_PLAN_FEEDBACK, &data, sizeof(data));
}

// 仅在设备任务复位，丢弃半帧及本轮尚未分发的事件
void CDevVision::ResetRx_()
{
    taskENTER_CRITICAL();
    rxCount_ = 0;
    xStreamBufferReset(rxStream_);
    xQueueReset(eventQueue_);
    hasReceived_.store(false);
    rxFault_.store(true);
    rxOverflow_.store(false);
    taskEXIT_CRITICAL();

    overflowCount_++;
}

/**
 * @brief 从USB接收流中分批读取数据，每个更新周期最多处理128字节
 */
void CDevVision::UpdateHandler_()
{
    if (deviceStatus == APP_RESET || !rxStream_ || !eventQueue_)return;

    // 字节丢失后放弃残帧，通知系统层本轮轨迹不完整
    if (rxOverflow_.load()) {
        ResetRx_();
        return;
    }

    uint8_t tempBuffer[128];
    const size_t len = xStreamBufferReceive(rxStream_, tempBuffer, sizeof(tempBuffer), 0);

    for (size_t i = 0; i < len; i++)
    {
        ParseByte_(tempBuffer[i]);
        if (rxOverflow_.load()) {
            ResetRx_();
            return;
        }
    }
}

/**
 * @brief 逐字节组帧，保留尚未收完整的帧
 */
void CDevVision::ParseByte_(uint8_t byte)
{
    if (rxCount_ >= sizeof(rxBuffer_))
    {
        lengthErrorCount_++;
        rxOverflow_.store(true);
        return;
    }

    rxBuffer_[rxCount_++] = byte;

    auto discard = [this](uint16_t count){
        rxCount_ -= count;
        if (rxCount_ > 0)std::memmove(rxBuffer_, rxBuffer_ + count, rxCount_);
    };

    while (rxCount_ > 0)
    {
        // 帧头不匹配时只丢一个字节，保留可能的下一个AA
        if (rxBuffer_[0] != 0xAA || (rxCount_ >= 2 && rxBuffer_[1] != 0x55))
        {
            discard(1);
            continue;
        }

        if (rxCount_ < sizeof(SPkgHeader))return;

        SPkgHeader header{};
        std::memcpy(&header, rxBuffer_, sizeof(header));

        // 先校验指令和载荷长度，避免错误长度阻塞后续帧
        bool lengthValid = false;
        switch (header.cmdID)
        {
            case ID_TRAJ_POINT:
                lengthValid = header.dataLen == sizeof(SJointData);
                break;

            case ID_HEARTBEAT:
            case ID_PLAN_FAIL:
                lengthValid = header.dataLen == 0;
                break;

            case ID_STEP_DONE:
                lengthValid = header.dataLen == sizeof(uint16_t);
                break;

            default:
                break;
        }

        if (!lengthValid)
        {
            lengthErrorCount_++;
            discard(1);
            continue;
        }

        const uint16_t crcLen = sizeof(header) + header.dataLen;
        const uint16_t totalLen = crcLen + sizeof(uint16_t);
        if (rxCount_ < totalLen)return;

        // CRC16低字节在前，校验范围为帧头和载荷
        const uint16_t receivedCRC = rxBuffer_[crcLen] | (rxBuffer_[crcLen + 1] << 8);
        if (CCrcValidator::Crc16Verify(rxBuffer_, receivedCRC, crcLen) != APP_OK)
        {
            crcErrorCount_++;
            discard(1);
            continue;
        }

        if (header.cmdID == ID_HEARTBEAT)
        {
            rxTimestamp_.store(HAL_GetTick());
            hasReceived_.store(true);
            heartbeatCount_++;
        }
        else {
            ResolveRxPackage_(header.cmdID);
            if (rxOverflow_.load())return;
        }
        discard(totalLen);
    }
}

/**
 * @brief 将校验通过的上位机指令解析为系统层事件
 */
EAppStatus CDevVision::ResolveRxPackage_(uint16_t cmdID)
{
    const uint8_t* payload = rxBuffer_ + sizeof(SPkgHeader);
    SRxEvent event{};
    event.cmdID = static_cast<EPackageID>(cmdID);

    switch (event.cmdID)
    {
        case ID_TRAJ_POINT:
            // 保留上位机下发的六轴弧度值
            std::memcpy(&event.idx, payload, sizeof(event.idx));
            std::memcpy(event.joints, payload + sizeof(event.idx), sizeof(event.joints));
            break;

        case ID_PLAN_FAIL:
            // 规划失败帧无载荷
            break;

        case ID_STEP_DONE:
            std::memcpy(&event.step, payload, sizeof(event.step));
            if (event.step < 1 || event.step > 5)
            {
                dataErrorCount_++;
                return APP_ERROR;
            }
            break;

        default:
            return APP_ERROR;
    }

    if (xQueueSend(eventQueue_, &event, 0) != pdPASS)
    {
        queueErrorCount_++;
        rxOverflow_.store(true);
        return APP_ERROR;
    }

    return APP_OK;
}

/**
 * @brief 系统层非阻塞读取一个上位机事件
 */
bool CDevVision::ReadEvent(SRxEvent& event)
{
    if (!eventQueue_)return false;
    return xQueueReceive(eventQueue_, &event, 0) == pdPASS;
}

/**
 * @brief 判断最近一秒内是否收到有效指令，空闲时仍允许发送关节反馈
 */
void CDevVision::HeartbeatHandler_()
{
    if (deviceStatus == APP_RESET)return;

    if (!IsOnline())
    {
        visionStatus = EVisionStatus::OFFLINE;
        deviceStatus = APP_ERROR;
    }
    else
    {
        visionStatus = EVisionStatus::ONLINE;
        deviceStatus = APP_OK;
    }
}

bool CDevVision::IsOnline() const
{
    const uint32_t lastRx = rxTimestamp_.load();
    return hasReceived_.load() && HAL_GetTick() - lastRx <= 500;
}

} // namespace my_engineer
