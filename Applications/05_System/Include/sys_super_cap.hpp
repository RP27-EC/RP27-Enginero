/******************************************************************************
 * @brief        超级电容系统类
 *
 * @file         sys_super_cap.hpp
 * @author       My(3442310275@qq.com)
 * @version      V1.0
 * @date         2026-11-06
 *
 * @copyright    Copyright (c) 2026
 *
 ******************************************************************************/
#ifndef SYS_SUPER_CAP_HPP
#define SYS_SUPER_CAP_HPP

#include "sys_common.hpp"
#include "Device.hpp"

namespace my_engineer{
/*
 * @brief 超级电容系统类
 * 
*/
class CSystemSuperCap final : public CSystemBase
{
public:
    // 定义超级电容系统初始化参数结构体
    struct SSystemInitParam_SuperCap : public SSystemInitParam_Base
    {
        EDeviceID superCapDevID = EDeviceID::DEV_NULL; ///< 超级电容设备ID
    };

    // 定义超级电容系统发送信息结构体
    /**
     * @brief 超级电容信息包结构体
     */
    struct SuperCapInfoPack
    {
        int16_t now_chassis_power; // 当前底盘消耗功率
        int16_t now_cap_V;         // 当前电容组电压
        int16_t now_cap_I;         // 当前电容组电流

        struct bit_state_struct
        {
            uint8_t ability : 1;               // 电容是否有放电能力，0为无，1为有
            uint8_t is_in_pre_charge_mode : 1; // 是否在预充电模式，0为否，1为是

            uint8_t unuse : 6; // 暂时未使用
        } bit_state;
    } __packed superCapinfo = {};

    /**
     * @brief 超级电容控制信息包结构体
     */
    struct SuperCapControlPack
    {
        uint8_t chassis_power_buffer; // 底盘能量缓冲
        uint16_t chassis_power_limit; // 机器人底盘功率限制上限
        int16_t cap_power_out_limit;  // 电容放电功率限制，定义为负值
        uint16_t cap_power_in_limit;  // 电容充电功率限制，定义为正值

        struct bit_control_struct
        {
            uint8_t cap_switch : 1;         // 电容开关，1为开，0为关
            uint8_t turbo_mode : 1;         // 是否使用缓冲能量来充电，0为不用，1为用
            uint8_t pre_charge_mode_en : 1; // 是否使能预充电模式，0为不使能，1为使能

            uint8_t unuse : 5; // 暂时未使用
        } bit_control;
    } __packed superCapControl = {};

    //初始化系统
    EAppStatus InitSystem(SSystemInitParam_Base *pStruct) final;

    bool IsOnline() const {
        return psupercap_ != nullptr &&
               psupercap_->superCapStatus == CDevSuperCap::ESuperCapStatus::ONLINE;
    }
    
private:
    CDevSuperCap *psupercap_ = nullptr;

    void UpdateHandler_() final;

    void HeartbeatHandler_() final;

    void UpdateSuperCapRxData_();

    void UpdateSuperCapTxPkg_();

    float MapInt16(int16_t value, float rawMin, float rawMax, float mappedMin, float mappedMax)
{
    float raw = static_cast<float>(value);
    if (raw < rawMin) raw = rawMin;
    if (raw > rawMax) raw = rawMax;
    return mappedMin + (raw - rawMin) * (mappedMax - mappedMin) / (rawMax - rawMin);
}
};

extern CSystemSuperCap SysSuperCap;

}//namespace my_engineer

#endif
