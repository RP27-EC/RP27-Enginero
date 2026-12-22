/******************************************************************************
 * @brief        
 * 
 * @file         sys_vison.cpp
 * @author       Fish_Joe (2328339747@qq.com)
 * @version      V1.0
 * @date         2025-03-13
 * 
 * @copyright    Copyright (c) 2025
 * 
 ******************************************************************************/

#include "Core.hpp"
#include "proc_common.hpp"

namespace my_engineer{

CSystemVision SysVision;

/**
 * @brief 初始化视觉系统
 * 
 * @param param 
 * @return EAppStatus 
 */
EAppStatus CSystemVision::InitSystem(SSystemInitParam_Base *param) {
	
	// 检查参数及ID是否为空
	if (param == nullptr) return APP_ERROR;
	if (param->systemID == ESystemID::SYS_NULL) return APP_ERROR;

	// 类型转换
	auto &visionParam = *reinterpret_cast<SSystemInitParam_Vision *>(param);

	// 初始化视觉设备
	systemID = visionParam.systemID;
	auto it = DeviceIDMap.find(visionParam.visionDevID);
	if (it != DeviceIDMap.end() && it->second != nullptr) {
		pVision_ = static_cast<CDevVision *>(it->second);
	}

	auto it_arm = ModuleIDMap.find(EModuleID::MOD_ARM);
	if (it_arm != ModuleIDMap.end())pArm_ = static_cast<CModArm *>(it_arm->second);

    trajQueue_ = xQueueCreateStatic(TRAJ_COUNT, sizeof(STrajPoint), trajQueueStorage_, &trajQueueControl_);
    if (!trajQueue_)return APP_ERROR;

	// 注册系统
	RegisterSystem_();

	systemStatus = APP_ERROR;
	return APP_OK;
}

/**
 * @brief 登记规划请求，等待系统任务统一发送
 */
EAppStatus CSystemVision::SendStep(uint16_t step)
{
    if (step < 1 || step > 5 || !IsOnline() || HasRxFault())return APP_ERROR;

    auto idle = CDevVision::ID_NULL;
    auto cmd = static_cast<CDevVision::EPackageID>(step);
    return request_.compare_exchange_strong(idle, cmd) ? APP_OK : APP_BUSY;
}

EAppStatus CSystemVision::SendAbort()
{
    request_.store(CDevVision::ID_STEP_ABORT);
    return APP_OK;
}

CSystemVision::SPlanInfo CSystemVision::GetPlanInfo() const
{
    taskENTER_CRITICAL();
    auto info = snapshot_;
    taskEXIT_CRITICAL();
    return info;
}

bool CSystemVision::ReadTrajPoint(STrajPoint& point)
{
    return xQueueReceive(trajQueue_, &point, 0) == pdPASS;
}

void CSystemVision::ClearTraj_()
{
    xQueueReset(trajQueue_);
    finishedIdx_.store(0xFFFF);
    robotInfo.idx = 0xFFFF;
}

// 溢出后取消本轮轨迹，等新的心跳恢复通信
void CSystemVision::RecoverRx_()
{
    recovering_.store(true);
    faultHeartbeat_ = pVision_->HeartbeatCount();
    if (IsBusy())SendAbort();
    ClearTraj_();
    planInfo.isPlanFail = true;
    planInfo.isStepDone = false;
}

void CSystemVision::UpdateHandler_()
{
    if (!pVision_)return;

    // 故障交接期间保持Core禁止取点
    taskENTER_CRITICAL();
    const bool fault = pVision_->TakeRxFault();
    if (fault)recovering_.store(true);
    taskEXIT_CRITICAL();
    if (fault)RecoverRx_();

    UpdatePlanInfo_();
    SendRequest_();

    taskENTER_CRITICAL();
    snapshot_ = planInfo;
    taskEXIT_CRITICAL();

    if (IsRecovering() && !IsBusy() && IsOnline() && pVision_->HeartbeatCount() != faultHeartbeat_)
        recovering_.store(false);

    SendFeedback_();
    UpdateUiPointInfo_();
}

/**
 * @brief 轨迹点按序入队，失败和完成帧直接处理
 */
void CSystemVision::UpdatePlanInfo_()
{
    CDevVision::SRxEvent event{};
    while (pVision_->ReadEvent(event)) {
        if (HasRxFault() || request_.load() == CDevVision::ID_STEP_ABORT)continue;

        switch (event.cmdID) {
            case CDevVision::ID_TRAJ_POINT:
            {
                if (!planInfo.currentStep)break;
                if (event.idx != uint16_t(planInfo.idx + 1)) {
                    planInfo.isPlanFail = true;
                    SendAbort();
                    break;
                }

                STrajPoint point{};
                point.idx = event.idx;
                point.generation = planInfo.generation;
                std::memcpy(point.joints, event.joints, sizeof(point.joints));

                if (xQueueSend(trajQueue_, &point, 0) != pdPASS) {
                    RecoverRx_();
                    break;
                }
                planInfo.idx = event.idx;
                break;
            }

            case CDevVision::ID_PLAN_FAIL:
            case CDevVision::ID_STEP_DONE:
            {
                if (!planInfo.currentStep)break;
                if (event.cmdID == CDevVision::ID_STEP_DONE) {
                    if (event.step != planInfo.currentStep)break;
                    if (planInfo.idx == 0xFFFF || finishedIdx_.load() != planInfo.idx)break;
                }

                auto active = static_cast<CDevVision::EPackageID>(planInfo.currentStep);
                planInfo.isPlanFail = event.cmdID == CDevVision::ID_PLAN_FAIL;
                planInfo.isStepDone = event.cmdID == CDevVision::ID_STEP_DONE;
                planInfo.step = event.step;
                planInfo.currentStep = 0;

                // 收帧期间若有打断请求，保留打断请求
                request_.compare_exchange_strong(active, CDevVision::ID_NULL);
                if (planInfo.isPlanFail)ClearTraj_();
                break;
            }

            default:
                break;
        }
    }
}

/**
 * @brief USB忙时保留请求，成功提交后等待上位机返回结果
 */
void CSystemVision::SendRequest_()
{
    auto cmd = request_.load();
    if (cmd == CDevVision::ID_NULL)return;

    if (cmd == CDevVision::ID_STEP_ABORT)
    {
        if (planInfo.currentStep)ClearTraj_();
        planInfo.currentStep = 0;
        planInfo.isPlanFail = true;
        planInfo.isStepDone = false;
        if (pVision_->SendPackage(cmd) != APP_OK)return;
        request_.store(CDevVision::ID_NULL);
        return;
    }

    if (planInfo.currentStep || HasRxFault())return;
    if (pVision_->SendPackage(cmd) != APP_OK)return;

    planInfo = {};
    planInfo.generation = ++generation_;
    planInfo.currentStep = cmd;
    ClearTraj_();
}

/**
 * @brief 六轴实测角由度转为弧度，保持各轴方向和零点
 */
void CSystemVision::UpdateRobotInfo_()
{
    ReadArmjoint(*pArm_, robotInfo.joints);
    for (auto& angle : robotInfo.joints)angle = deg2rad(angle);
}

/**
 * @brief 插值完成后立即反馈，100ms没有新点后以50Hz反馈
 */
void CSystemVision::SendFeedback_()
{
    if (!pArm_ || !pArm_->armInfo.isModuleAvailable)return;

    const uint32_t now = HAL_GetTick();
    const uint16_t idx = finishedIdx_.load();
    if (robotInfo.idx != idx) {
        robotInfo.idx = idx;
        lastPointTime_ = now;
        feedbackPending_ = true;
    }

    if (!feedbackPending_ && (now - lastPointTime_ < 100 || now - lastFeedbackTime_ < 20))return;

    UpdateRobotInfo_();
    if (pVision_->SendFeedback(robotInfo.idx, robotInfo.joints) == APP_OK)
    {
        lastFeedbackTime_ = now;
        feedbackPending_ = false;
    }
}

void CSystemVision::HeartbeatHandler_()
{
    if (systemStatus == APP_RESET || !pVision_)return;
    systemStatus = pVision_->visionStatus == CDevVision::EVisionStatus::ONLINE ? APP_OK : APP_ERROR;
}

/**
 * @brief 预留上位机在线状态、当前步骤和完成状态的UI更新入口
 */
EAppStatus CSystemVision::UpdateUiPointInfo_()
{
    return APP_OK;
}

} // namespace my_engineer



