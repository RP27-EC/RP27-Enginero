/******************************************************************************
 * @brief
 *
 * @file         dev_super_cap.hpp
 * @author       My(3442310275@qq.com)
 * @version      V1.0
 * @date         2026-11-06
 *
 * @copyright    Copyright (c) 2026
 *
 ******************************************************************************/

 #include "dev_super_cap.hpp"

 namespace my_engineer{

     float MapInt16(int16_t value, float rawMin, float rawMax, float mappedMin, float mappedMax)
     {
         float raw = static_cast<float>(value);
         if (raw < rawMin)
             raw = rawMin;
         if (raw > rawMax)
             raw = rawMax;
         return mappedMin + (raw - rawMin) * (mappedMax - mappedMin) / (rawMax - rawMin);
     }

    /**
     * @brief 初始化超级电容设备 
     * 
     * @retval EAppStatus
     */
    EAppStatus CDevSuperCap::InitDevice(const SDevInitParam_Base *pStructInitParam){

        // 检查param是否正确
        if (pStructInitParam == nullptr) return APP_ERROR;
        if (pStructInitParam->deviceID == EDeviceID::DEV_NULL) return APP_ERROR;

        // 类型转换
        auto &superCapParam = *static_cast<const SDevInitParam_SuperCap *>(pStructInitParam);
        deviceID = superCapParam.deviceID;
        canInterface_ = reinterpret_cast<CInfCAN *>(InterfaceIDMap.at(superCapParam.interfaceID));

        // 初始化CAN接收节点
        auto canRxID = ID_SUPER_CAP_RX;
        canRxNode_.InitRxNode(superCapParam.interfaceID, canRxID, 
                                    CInfCAN::ECanFrameType::DATA, 
                                    CInfCAN::ECanFrameDlc::DLC_8);

        // 初始化CAN发送节点
        auto canTxID = ID_SUPER_CAP_TX;
        canTxNode_.InitTxNode(superCapParam.interfaceID, canTxID, 
                                    CInfCAN::ECanFrameType::DATA, 
                                    CInfCAN::ECanFrameDlc::DLC_8);

        RegisterDevice_(); ///< 注册设备

        deviceStatus = APP_OK;
        superCapStatus = ESuperCapStatus::OFFLINE;

        return APP_OK;
    }

    /**
     * @brief 发送信息
     * 
     * @details 将从系统层获取，已经存到设备层结构体中的数据填入can发送缓冲区
     * 
     * @retval EAppStatus
     */
    EAppStatus CDevSuperCap::SendPackage(EPackageID packageID){

        // 检查设备状态
        if (deviceStatus == APP_RESET)
            return APP_ERROR;

        std::array<uint8_t, 8> data_buf{};

        // 根据包ID选择发送数据
        switch (packageID)
        {
        case EPackageID::ID_CONTROL_INFO:
            {
                //获取数据
                memcpy(data_buf.data(), &superCapControl_pkt, sizeof(superCapControl_pkt));

                // 填充数据帧
                Modify_CanTxData(data_buf.data());
            
            break;
            }
        default:
            return APP_ERROR;
        }

        canTxNode_.Transmit();

        return APP_OK;
    }

  /**
  * @brief 更新设备
  * 
  * @retval EappStatus
  */
     void CDevSuperCap::UpdateHandler_()
    {
        if (deviceStatus == APP_RESET)
            return;

        // 解析接收数据包
        ResolveRxPackage_();
    }

     /**
      * @brief 设备心跳
      *
      * @retval EAppStatus
      */
     void CDevSuperCap::HeartbeatHandler_()
    {

     if (deviceStatus == APP_RESET)
         return;

     if (HAL_GetTick() - lastHeartbeatTime_ > 2000)
     {
         deviceStatus = APP_ERROR;
         superCapStatus = ESuperCapStatus::OFFLINE;
     }
     else
     {
         deviceStatus = APP_OK;
         superCapStatus = ESuperCapStatus::ONLINE;
     }
    }

    /**
     * @brief 解析接收数据包
     *
     * @retval EAppStatus
     */
    EAppStatus CDevSuperCap::ResolveRxPackage_()
    {
        // 检查设备状态
        if (deviceStatus == APP_RESET)
            return APP_ERROR;

        if (canRxNode_.timestamp >= lastHeartbeatTime_)
        {
            SuperCapInfoPack superCapInfo = *reinterpret_cast<SuperCapInfoPack *>(canRxNode_.dataBuffer.data());

            memcpy(&superCapinfo_pkt, &superCapInfo, sizeof(superCapinfo_pkt));
            superCapinfo_pkt.now_chassis_power = static_cast<float>(superCapinfo_pkt.now_chassis_power);
            
            superCapinfo_pkt.now_cap_V = MapInt16(superCapinfo_pkt.now_cap_V, -32000.0f, 32000.0f, 0.0f, 25.0f);
            superCapinfo_pkt.now_cap_I = MapInt16(superCapinfo_pkt.now_cap_I, -32000.0f, 32000.0f, -16.0f, 16.0f);

            rxTimestamp_ = canRxNode_.timestamp; ///< 更新时间戳
        }
        lastHeartbeatTime_ = canRxNode_.timestamp;

        return APP_OK;
    }

    /**
     * @brief 判断超电是否可用
     * @retval bool
     */
    bool CDevSuperCap::IsSuperCapUsable() {

        return superCapinfo_pkt.bit_state.ability       ///<超电可用
        && superCapStatus == ESuperCapStatus::ONLINE    ///<超电在线
        && superCapinfo_pkt.now_cap_V > 5               ///<超电电压大于5V
        && superCapControl_pkt.bit_control.cap_switch;  ///<超电开关打开
    }

}//my_engineer
