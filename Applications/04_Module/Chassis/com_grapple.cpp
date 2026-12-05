/******************************************************************************
 * @brief        定义勾爪组件
 *
 * @file         com_grapple.cpp
 * @author       my(3442310275@qq.com)
 * @version      V1.0
 * @date         2026-11-18
 *
 * @copyright    Copyright (c) 2027
 *
 ******************************************************************************/

#include "mod_chassis.hpp"
#include "algo_other.hpp"

namespace my_engineer
{

    /**
     * @brief 初始化勾爪关节组件
     *
     * @param param
     * @return EAppStatus
     */
    EAppStatus CModChassis::CComGrapple::InitComponent(SModInitParam_Base &param)
    {

        // 检查param是否正确
        if (param.moduleID == EModuleID::MOD_NULL)
            return APP_ERROR;

        // 类型转换
        auto chassisParam = static_cast<SModInitParam_Chassis &>(param);

        // 保存电机和陀螺仪指针
        motor[L] = MotorIDMap.at(chassisParam.grappleMotorID_L);
        motor[R] = MotorIDMap.at(chassisParam.grappleMotorID_R); ///< 通过索引找到初始注册的电机

        // 初始化PID控制器
        mitCtrl_p[L].kp = chassisParam.Grapple_L_kp;
        mitCtrl_p[L].kd = chassisParam.Grapple_L_kd;
        mitCtrl_p[L].tau = chassisParam.Grapple_L_tau;
        mitCtrl_p[R].kp = chassisParam.Grapple_R_kp;
        mitCtrl_p[R].kd = chassisParam.Grapple_R_kd;
        mitCtrl_p[R].tau = chassisParam.Grapple_R_tau;
        mitCtrl_sp[L].kd = chassisParam.Grapple_L_kd;
        mitCtrl_sp[R].kd = chassisParam.Grapple_R_kd;

        chassisParam.GrapplePosPidParam_L.threadNum = 1;
        chassisParam.GrapplePosPidParam_R.threadNum = 1;
        chassisParam.GrappleSpdPidParam_L.threadNum = 1;
        chassisParam.GrappleSpdPidParam_R.threadNum = 1;
        GrapplePosPid[L].InitPID(&chassisParam.GrapplePosPidParam_L);
        GrapplePosPid[R].InitPID(&chassisParam.GrapplePosPidParam_R);
        GrappleSpdPid[L].InitPID(&chassisParam.GrappleSpdPidParam_L);
        GrappleSpdPid[R].InitPID(&chassisParam.GrappleSpdPidParam_R);

        Component_FSMFlag_ = FSM_RESET;
        componentStatus = APP_OK;

        return APP_OK;
    }

	float test_angle_err_1=0;
	float test_angle_err_2=0;
    /**
     * @brief 更新勾爪组件
     *
     * @return EAppStatus
     */
    EAppStatus CModChassis::CComGrapple::UpdateComponent()
    {
        // 检查组件状态
        if (componentStatus == APP_RESET)
            return APP_ERROR;

        CDevMtrDM_MIT *pMtr[2];
        pMtr[L] = static_cast<CDevMtrDM_MIT *>(motor[L]);
        pMtr[R] = static_cast<CDevMtrDM_MIT *>(motor[R]);

        // 更新组件信息
        GrappleInfo.pos_L = rad2deg(pMtr[L]->motorPhyAngle);
        GrappleInfo.pos_R = rad2deg(pMtr[R]->motorPhyAngle);
        GrappleInfo.speed_L = pMtr[L]->motorPhySpeed; ///<rad/s
        GrappleInfo.speed_R = pMtr[R]->motorPhySpeed;
        GrappleInfo.torque_L = pMtr[L]->motorPhyTorque;
        GrappleInfo.torque_R = pMtr[R]->motorPhyTorque;

        GrappleInfo.is_arrived = (fabs(GrappleCmd.L_Set_Angle - GrappleInfo.pos_L) < 0.3f && fabs(GrappleCmd.R_Set_Angle - GrappleInfo.pos_R) < 0.3f);


        switch (Component_FSMFlag_)
        {
        case FSM_RESET:
        {
            pMtr[L]->Control_MIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            pMtr[R]->Control_MIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            GrappleCmd = SGrappleCommand();
            return APP_OK;
        }

        case FSM_PREINIT:
        {
            GrappleCmd.L_Set_Angle = CHASSIS_GRAPPLE_INIT_ECD_L;
            GrappleCmd.R_Set_Angle = CHASSIS_GRAPPLE_INIT_ECD_R; ///< 初始化勾爪

            Component_FSMFlag_ = FSM_INIT;
            return APP_OK;
        }

        case FSM_INIT:
        {
			test_angle_err_1 = fabs(GrappleInfo.pos_L - GrappleCmd.L_Set_Angle);
			test_angle_err_2= fabs(GrappleInfo.pos_R - GrappleCmd.R_Set_Angle);
            _UpdateGrappleAngle(0.01f, 0.04f);

            if (deg2rad(fabs(GrappleInfo.pos_L - GrappleCmd.L_Set_Angle)) < 0.05 && deg2rad(fabs(GrappleInfo.pos_R - GrappleCmd.R_Set_Angle)) < 0.05)
            {
                Component_FSMFlag_ = FSM_CTRL;
                parent->grapplectrlmode = SGrappleCtrlMode::GRAPPLE_WAIT;
                componentStatus = APP_OK;
            }
            pMtr[L]->Control_MIT(mitCtrl_p[L].kp, mitCtrl_p[L].kd, deg2rad(next_angle[L]) * L_GRAPPLE_DIR, 0.0f, 0.0f);
            pMtr[R]->Control_MIT(mitCtrl_p[R].kp, mitCtrl_p[R].kd, deg2rad(next_angle[R]) * R_GRAPPLE_DIR, 0.0f, 0.0f);
            return APP_OK;
        }

        case FSM_CTRL:
        {
            _UpdateGrappleState();
            return APP_OK;
        }

        default:
        {
            componentStatus = APP_ERROR;
            return APP_ERROR;
        }
        }

        return APP_OK;
    }

    EAppStatus CModChassis::CComGrapple::_UpdateGrappleState()
    {
        CDevMtrDM_MIT *pMtr[2];
        pMtr[L] = static_cast<CDevMtrDM_MIT *>(motor[L]);
        pMtr[R] = static_cast<CDevMtrDM_MIT *>(motor[R]);
        
        // 标志位由外界控制，切换当前模式
        switch (parent->grapplectrlmode)
        {
        case SGrappleCtrlMode::GRAPPLE_WAIT:
        {

            //保持在初始位置
            GrappleCmd.L_Set_Angle = CHASSIS_GRAPPLE_INIT_ECD_L;
            GrappleCmd.R_Set_Angle = CHASSIS_GRAPPLE_INIT_ECD_R;
            _UpdateGrappleAngle(0.01f, 0.04f);
            pMtr[L]->Control_MIT(mitCtrl_p[L].kp, mitCtrl_p[L].kd, deg2rad(next_angle[L]) * L_GRAPPLE_DIR, 0.0f, 0.0f);
            pMtr[R]->Control_MIT(mitCtrl_p[R].kp, mitCtrl_p[R].kd, deg2rad(next_angle[R]) * R_GRAPPLE_DIR, 0.0f, 0.0f);
			return APP_OK;
        }

            case SGrappleCtrlMode::GRAPPLE_FIND_STEP:
        {
            // 判断是否找到台阶
            if (fabs(GrappleInfo.torque_L) > IS_FIND_STEP_TOR_DIFF)
            {
                left_grapple_is_on = true;
            }
            if (fabs(GrappleInfo.torque_R) > IS_FIND_STEP_TOR_DIFF)
            {
                right_grapple_is_on = true;
            }

            if (left_grapple_is_on && right_grapple_is_on)
            {
                left_grapple_is_on = false;
                right_grapple_is_on = false;
                parent->grapplectrlmode = SGrappleCtrlMode::GRAPPLE_CLIMBING;
            }

            // 没抓住台阶,复位
            else if (fabs(GrappleInfo.pos_L) >= fabs(CHASSIS_GRAPPLE_FIND_MAX_L) ||
                     fabs(GrappleInfo.pos_R) >= fabs(CHASSIS_GRAPPLE_FIND_MAX_R))
            {
                parent->grapplectrlmode = SGrappleCtrlMode::GRAPPLE_WAIT;
            }

            // 正常寻找速控
            else
            {
                pMtr[L]->Control_MIT(0.0f, mitCtrl_sp[L].kd, 0.0f, L_GRAPPLE_DIR*CHASSIS_GRAPPLE_FIND_SPEED, 0.0f);
                pMtr[R]->Control_MIT(0.0f, mitCtrl_sp[R].kd, 0.0f, R_GRAPPLE_DIR*CHASSIS_GRAPPLE_FIND_SPEED, 0.0f);
            }
            return APP_OK;
        }

        case SGrappleCtrlMode::GRAPPLE_CLIMBING:
        {

            GrappleCmd.L_Set_Angle = CHASSIS_GRAPPLE_ECD_MAX_L;
            GrappleCmd.R_Set_Angle = CHASSIS_GRAPPLE_ECD_MIN_R; // 开始上台阶

            _UpdateGrappleAngle(0.01f, 0.04f);

            pMtr[L]->Control_MIT(mitCtrl_p[L].kp, mitCtrl_p[L].kd, deg2rad(next_angle[L]), 0.0f, mitCtrl_p[L].tau);
            pMtr[R]->Control_MIT(mitCtrl_p[R].kp, mitCtrl_p[R].kd, deg2rad(next_angle[R]), 0.0f, mitCtrl_p[R].tau);

            if(deg2rad(fabs(GrappleInfo.pos_L - GrappleCmd.L_Set_Angle)) < 0.05 && deg2rad(fabs(GrappleInfo.pos_R - GrappleCmd.R_Set_Angle)) < 0.05)
            {
                if (fabs(GrappleInfo.torque_L) < GRAPPLE_RESET_TOR_DIFF
                && fabs(GrappleInfo.torque_R) < GRAPPLE_RESET_TOR_DIFF)
                {
                    parent->grapplectrlmode = SGrappleCtrlMode :: GRAPPLE_WAIT;
                }
            }
            

            return APP_OK;
        }

        case SGrappleCtrlMode::GRAPPLE_NONE:
        {
            left_grapple_is_on = false;
            right_grapple_is_on = false;
            Component_FSMFlag_ = FSM_INIT;
            return APP_ERROR;
        }
        }
    }

    /**
     * @brief 更新平滑后的目标角度
     */
    void CModChassis::CComGrapple::_UpdateGrappleAngle(float_t gradual_kp, float_t gradual_min)
    {
        next_angle[L] += (GrappleCmd.L_Set_Angle - next_angle[L]) * gradual_kp; ///< 一阶低通滤波，避免角度突变
        if (fabs(next_angle[L] - GrappleCmd.L_Set_Angle) < gradual_min)
        {
            next_angle[L] = GrappleCmd.L_Set_Angle; ///< 设定最小的分辨率
        }

        next_angle[R] += (GrappleCmd.R_Set_Angle - next_angle[R]) * gradual_kp; ///< 一阶低通滤波，避免角度突变
        if (fabs(next_angle[R] - GrappleCmd.R_Set_Angle) < gradual_min)
        {
            next_angle[R] = GrappleCmd.R_Set_Angle; ///< 设定最小的分辨率
        }
    }
    }
