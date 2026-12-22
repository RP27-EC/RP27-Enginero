/******************************************************************************
 * @brief        
 * 
 * @file         dev_vision.hpp
 * @author       Fish_Joe (2328339747@qq.com)
 * @version      V1.0
 * @date         2025-03-13
 * 
 * @copyright    Copyright (c) 2025
 * 
 ******************************************************************************/

#ifndef DEV_VISION_HPP
#define DEV_VISION_HPP

#include "dev_common.hpp"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "queue.h"

#include "algo_crc.hpp"
#include "inf_usb_cdc.hpp"

#include <atomic>
#include <cstring>

namespace my_engineer {

/**
 * @brief 视觉设备类
 * 
 */
class CDevVision final: public CDevBase{
public:

	struct SDevInitParam_Vision: public SDevInitParam_Base{
		EInterfaceID interfaceID = EInterfaceID::INF_NULL; ///< 串口ID
	};
  /**
   * @brief 定义一个视觉兑矿步骤的枚举类
   * 
   */
	enum EPackageID: uint16_t {
			ID_NULL = 0x0000,
			
			//STM32 -> 上位机
      ID_STEP_APPROACH = 0x0001,   ///< 接近目标
      ID_STEP_INSERT   = 0x0002,   ///< 插入
      ID_STEP_SHIFT    = 0x0003,   ///< 平移
      ID_STEP_ROT_P    = 0x0004,   ///< 绕P轴旋转
      ID_STEP_ROT_Q    = 0x0005,   ///< 绕Q轴旋转

      ID_PLAN_FEEDBACK = 0x0006,   ///< 六轴关节反馈

      ID_PLAN_REQ      = 0x0007,   ///< 绝对位姿请求
      ID_DELTA_REQ     = 0x0008,   ///< 相对位姿请求
      ID_ARC_REQ       = 0x0009,   ///< 圆弧规划请求

      // 上位机 -> STM32
      ID_TRAJ_POINT    = 0x000A,   ///< 轨迹点
      ID_PLAN_FAIL     = 0x000B,   ///< 规划失败
      ID_STEP_DONE     = 0x000C,   ///< 单步完成

      // STM32 -> 上位机
      ID_STEP_ABORT    = 0x000D,   ///< 强制打断
      ID_HEARTBEAT     = 0x000E,   ///< 上位机心跳
	};
	
  /**
   * @brief 数据帧头
   * 
   */
	struct SPkgHeader {
		uint8_t SOF[2] = {0xAA, 0x55}; ///< 包头

    uint8_t seq = 0;                ///< 帧序号

    uint16_t dataLen = 0;           ///< 载荷长度

    uint16_t cmdID = ID_NULL;       ///< 指令ID
	} __packed;
	
	/**
   * @brief 关节数据包
   * 
   */
  struct SJointData {
    uint16_t idx = 0;
    
    float joints[6] = {0};
  }__packed;
  
  /**
   * @brief 轨迹接受包
   * 
   */
  struct STrajPointPkg {
    SPkgHeader header;
    
    SJointData data;
    
    uint16_t CRC16 = 0;
  }__packed;
  
  /**
   * @brief 关节反馈发送包
   * 
   */
   struct SPlanFeedbackPkg {
       SPkgHeader header;
       
       SJointData data;
       
       uint16_t CRC16 = 0;
   }__packed;
   
  /**
   * @brief 指令包（debug用）
   * 
   */
   struct SCommandPkg {
       SPkgHeader header;
       
       uint16_t CRC16 = 0;
   }__packed;
   
  /**
   * @brief 接收步骤完成
   * 
   */
   struct SStepDonePkg {
      SPkgHeader header;
      
      uint16_t step = 0;
      
      uint16_t CRC16 = 0;
   }__packed;
   
  /**
   * @brief 绝对位姿与增量请求
   * 
   */
   struct SPoseRequestPkg {
    SPkgHeader header;

    float pose[6] = {0};

    uint16_t CRC16 = 0;

   } __packed;
   
   /**
    * @brief 圆弧规划请求
    * 
    */
   struct SArcRequestPkg {
    SPkgHeader header;

    float axisPoint[3] = {0};

    float axisDir[3] = {0};

    float theta = 0;

    uint16_t CRC16 = 0;

   } __packed;
   
   /**
    * @brief 接收事件结构体
    * 
    */
   struct SRxEvent {
       EPackageID cmdID = ID_NULL;
       
       uint16_t idx = 0;
       
       float joints[6] = {0};
       
       uint16_t step = 0;
   };
   
   bool ReadEvent(SRxEvent& event);

   bool IsOnline() const;
   bool HasRxFault() const { return rxFault_.load() || rxOverflow_.load(); }
   bool TakeRxFault() { return rxFault_.exchange(false); }
   uint32_t HeartbeatCount() const { return heartbeatCount_.load(); }
   
  enum class EVisionStatus {
    RESET,
    OFFLINE,
    ONLINE
  } visionStatus = EVisionStatus::RESET;

  CDevVision() { deviceType = EDevType::DEV_VISION; }

  EAppStatus InitDevice(const SDevInitParam_Base *pStructInitParam) override;
  
 /**
  * @brief 发送上位机协议数据包
  */
  EAppStatus SendPackage(EPackageID cmdID,const void* payload = nullptr,uint16_t dataLen = 0);
  
 /**
  * @brief 发送六轴实际关节反馈
  */
  EAppStatus SendFeedback(uint16_t idx, const float (&joints)[6]);
private:

	CInfUSB_CDC *usbInterface_ = nullptr; ///< USB CDC接口

    // 接收字节流
    static constexpr size_t RX_SIZE = 1024;

    uint8_t rxStorage_[RX_SIZE + 1] = {};

    StaticStreamBuffer_t rxControl_{};

    StreamBufferHandle_t rxStream_ = nullptr;

    // 协议解析缓存
    uint8_t rxBuffer_[64] = {};

    uint16_t rxCount_ = 0;

    // 接收事件队列
    static constexpr size_t EVENT_COUNT = 16;

    StaticQueue_t eventControl_{};

    uint8_t eventStorage_[
        EVENT_COUNT * sizeof(SRxEvent)
    ] = {};

    QueueHandle_t eventQueue_ = nullptr;

    // USB异步发送双缓冲
    uint8_t txBuffer_[2][64] = {};

    uint8_t txIndex_ = 0;

    uint8_t txSeq_ = 0;

    // 通信状态
    std::atomic<uint32_t> rxTimestamp_{0};

    std::atomic<bool> hasReceived_{false};

    std::atomic<bool> rxOverflow_{false};

    std::atomic<uint32_t> heartbeatCount_{0};
    uint32_t overflowCount_ = 0;
    uint32_t crcErrorCount_ = 0;

    uint32_t queueErrorCount_ = 0;

    uint32_t lengthErrorCount_ = 0;

    uint32_t dataErrorCount_ = 0;

    std::atomic<bool> rxFault_{false}; ///< 接收流或事件队列溢出

    void UpdateHandler_() override;

    void HeartbeatHandler_() override;

    void ResetRx_();
    void ParseByte_(uint8_t byte);

    EAppStatus ResolveRxPackage_(uint16_t cmdID);
};

} // namespace my_engineer

#endif // DEV_VISION_HPP
