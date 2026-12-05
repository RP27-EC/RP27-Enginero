/******************************************************************************
 * @brief        超电设备类
 *
 * @file         dev_super_cap.hpp
 * @author       My(3442310275@qq.com)
 * @version      V1.0
 * @date         2026-11-06
 *
 * @copyright    Copyright (c) 2026
 *
 ******************************************************************************/
#ifndef DEV_SUPER_CAP_HPP
#define DEV_SUPER_CAP_HPP

#include "dev_common.hpp"
#include "inf_can.hpp"

#define ID_SUPER_CAP_TX 0x222
#define ID_SUPER_CAP_RX 0x211
//#define ID_WIRELESS_CHARGE 0x212

namespace my_engineer{

/*
 * @brief 超级电容类
 * 
*/
class CDevSuperCap final : public CDevBase
{
public:

    struct SDevInitParam_SuperCap : public SDevInitParam_Base
    {
        EInterfaceID interfaceID = EInterfaceID::INF_NULL; ///< canID
    };

    enum EPackageID : uint8_t
    {
        ID_NULL = 0,        ///< Null Package ID
        ID_SUPERCAP_INFO,   ///< The Super Capacitor Information Package ID
        ID_CONTROL_INFO,    ///< The Control Information Package ID
    };

    /**
     * @brief 超级电容信息包结构体
     */
     struct SuperCapInfoPack{
         int16_t now_chassis_power; // 当前底盘消耗功率
         int16_t now_cap_V;         // 当前电容组电压
         int16_t now_cap_I;         // 当前电容组电流

         struct  bit_state_struct
         {
             uint8_t ability : 1;               // 电容是否有放电能力，0为无，1为有
             uint8_t is_in_pre_charge_mode : 1; // 是否在预充电模式，0为否，1为是

             uint8_t unuse : 6; // 暂时未使用
         } bit_state;
     } __packed superCapinfo_pkt = {};

     /**
      * @brief 超级电容控制信息包结构体
      */
     struct SuperCapControlPack{
         uint8_t chassis_power_buffer; // 底盘能量缓冲
         uint16_t chassis_power_limit; // 机器人底盘功率限制上限
         int16_t cap_power_out_limit;  // 电容放电功率限制，定义为负值
         uint16_t cap_power_in_limit;  // 电容充电功率限制，定义为正值

         struct  bit_control_struct
         {
             uint8_t cap_switch : 1;         // 电容开关，1为开，0为关
             uint8_t turbo_mode : 1;         // 是否使用缓冲能量来充电，0为不用，1为用
             uint8_t pre_charge_mode_en : 1; // 是否使能预充电模式，0为不使能，1为使能

             uint8_t unuse : 5; // 暂时未使用
         } bit_control;
     } __packed superCapControl_pkt = {};

     enum class ESuperCapStatus
     {
         RESET,
         OFFLINE,
         ONLINE,
     } superCapStatus = ESuperCapStatus::RESET; ///< 超级电容状态

    CDevSuperCap() { deviceType = EDevType::DEV_SUPER_CAP; }

    EAppStatus InitDevice(const SDevInitParam_Base *pStructInitParam) override;

    EAppStatus SendPackage(EPackageID packageID) ;

    bool IsSuperCapUsable() ;

    /**
     * @brief 修改CAN发送数据
     */
    EAppStatus Modify_CanTxData(uint8_t *data)
    {
        if (data == nullptr)
            return APP_ERROR;
        std::copy(data, data + canTxNode_.dataBuffer.size(), canTxNode_.dataBuffer.begin());
        return APP_OK;
    }

    private:
        CInfCAN *canInterface_ = nullptr; ///< CAN接口指针

        CInfCAN::CCanRxNode canRxNode_; ///< 定义接收节点

        CInfCAN::CCanTxNode canTxNode_; ///< 定义发送节点

        std::array<uint8_t, 7> rxBuffer_ = {0}; ///< 接收缓冲区

        uint32_t rxTimestamp_ = 0; ///< 接收时间戳

        void UpdateHandler_() override;

        void HeartbeatHandler_() override;

        EAppStatus ResolveRxPackage_();
};

}//my_engineer

#endif
