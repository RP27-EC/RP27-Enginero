/******************************************************************************
 * @brief        超级电容系统类
 *
 * @file         sys_super_cap.cpp
 * @author       My(3442310275@qq.com)
 * @version      V1.0
 * @date         2026-11-06
 *
 * @copyright    Copyright (c) 2026
 *
 ******************************************************************************/

 #include "sys_super_cap.hpp"
 #include "sys_referee.hpp"

 namespace my_engineer{

     CSystemSuperCap SysSuperCap;

     /**
      * @brief 初始化超级电容系统
      *
      * @param pStructInitParam 系统初始化参数结构体指针
      * @return EAppStatus 系统状态
      */
     EAppStatus CSystemSuperCap::InitSystem(SSystemInitParam_Base *pStructInitParam)
     {
         // 检查参数及ID是否为空
         if (pStructInitParam == nullptr)
             return APP_ERROR;
         if (pStructInitParam->systemID == ESystemID::SYS_NULL)
             return APP_ERROR;

         // 类型转换
         auto &param = *reinterpret_cast<SSystemInitParam_SuperCap *>(pStructInitParam);

         // 初始化超级电容设备指针
         systemID = param.systemID;
         auto it = DeviceIDMap.find(param.superCapDevID);
         if (it != DeviceIDMap.end() && it->second != nullptr)
         {
             psupercap_ = static_cast<CDevSuperCap *>(it->second);
         }

         // 注册系统
         RegisterSystem_();

         systemStatus = APP_ERROR; ///< 初始化为error
         return APP_OK;
     }

    /**
     * @brief 更新处理
     * 
     */
    void CSystemSuperCap::UpdateHandler_()
    {
        // 检查系统状态
        if (systemStatus != APP_OK) return;

        if (!psupercap_) return;

        UpdateSuperCapRxData_();

        UpdateSuperCapTxPkg_();

        // 获取当前系统时间
        uint32_t now = HAL_GetTick();
        static uint32_t last_control_send_time = 0;
        static uint32_t last_backarm_send_time = 0;
        static uint32_t last_forwardarm_send_time = 0;

        //50hz通信
        if (now - last_control_send_time >= 10) {
            psupercap_->SendPackage(CDevSuperCap::EPackageID::ID_CONTROL_INFO);
            last_control_send_time = now;
        }
    }

    /**
     * @brief 更新超电信息
     * 
     */
    void CSystemSuperCap::UpdateSuperCapRxData_()
    {
        if(systemStatus != APP_OK) return;
        if (!psupercap_) return;

        superCapinfo.now_chassis_power = psupercap_->superCapinfo_pkt.now_chassis_power;
        superCapinfo.now_cap_V = psupercap_->superCapinfo_pkt.now_cap_V;
        superCapinfo.now_cap_I = psupercap_->superCapinfo_pkt.now_cap_I;
        superCapinfo.bit_state.ability = psupercap_->superCapinfo_pkt.bit_state.ability;
        superCapinfo.bit_state.is_in_pre_charge_mode = psupercap_->superCapinfo_pkt.bit_state.is_in_pre_charge_mode;
    }

    /**
     * @brief 更新超电发送包
     * 
     */
    void CSystemSuperCap::UpdateSuperCapTxPkg_()
    {
        if(systemStatus != APP_OK) return;
        if (!psupercap_) return;

        // 通过系统容器查找裁判系统，并读取裁判系统更新后的底盘功率信息。
        auto it_referee = SystemIDMap.find(ESystemID::SYS_REFEREE);
        if (it_referee != SystemIDMap.end() && it_referee->second != nullptr) {
            auto *referee = static_cast<CSystemReferee *>(it_referee->second);
            const auto &refereeChassis = referee->refereeInfo.chassis;
            const bool refereeOnline = (referee->systemStatus == APP_OK);

            superCapControl.chassis_power_buffer = refereeOnline
                ? static_cast<uint8_t>(std::min<uint16_t>(refereeChassis.energyBuffer, 255U))
                : 0;
            superCapControl.chassis_power_limit = refereeOnline ? refereeChassis.maxPower : 40;
        } else {
            superCapControl.chassis_power_buffer = 0;
            superCapControl.chassis_power_limit = 0;
        }

        // 超电控制参数
        superCapControl.cap_power_out_limit = -300;
        superCapControl.cap_power_in_limit = 300;
        superCapControl.bit_control.cap_switch = 1;
        superCapControl.bit_control.turbo_mode = 0;
        superCapControl.bit_control.pre_charge_mode_en = 0;

        psupercap_->superCapControl_pkt.chassis_power_buffer = superCapControl.chassis_power_buffer;
        psupercap_->superCapControl_pkt.chassis_power_limit = superCapControl.chassis_power_limit;
        psupercap_->superCapControl_pkt.cap_power_out_limit = superCapControl.cap_power_out_limit;
        psupercap_->superCapControl_pkt.cap_power_in_limit = superCapControl.cap_power_in_limit;
        psupercap_->superCapControl_pkt.bit_control.cap_switch = superCapControl.bit_control.cap_switch;
        psupercap_->superCapControl_pkt.bit_control.turbo_mode = superCapControl.bit_control.turbo_mode;
        psupercap_->superCapControl_pkt.bit_control.pre_charge_mode_en = superCapControl.bit_control.pre_charge_mode_en;
    }

    /**
     * @brief 心跳处理
     * 
     */
    void CSystemSuperCap::HeartbeatHandler_()
    {
        systemStatus = APP_OK;
    }

 }
