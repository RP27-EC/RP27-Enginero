/******************************************************************************
 * @brief        
 * 
 * @file         sys_vision.hpp
 * @author       Fish_Joe (2328339747@qq.com)
 * @version      V1.0
 * @date         2025-03-13
 * 
 * @copyright    Copyright (c) 2025
 * 
 ******************************************************************************/

#ifndef SYS_VISION_HPP
#define SYS_VISION_HPP

#include "sys_common.hpp"
#include "Device.hpp"
#include "mod_arm.hpp"
#include <atomic>

namespace my_engineer {

/**
 * @brief 视觉系统类
 * 
 */
class CSystemVision final: public CSystemBase{
public:

	// 定义视觉系统初始化参数结构体
	struct SSystemInitParam_Vision: public SSystemInitParam_Base{
		EDeviceID visionDevID = EDeviceID::DEV_NULL; ///< 视觉设备ID
	};

	struct STrajPoint {
        uint16_t idx = 0;
        float_t joints[6] = {};
        uint32_t generation = 0;
    };

    struct SPlanInfo {
        uint32_t generation = 0;
        uint16_t idx = 0xFFFF;           ///< 已接收序号
        uint16_t currentStep = 0;
        uint16_t step = 0;
        bool isPlanFail = false;
        bool isStepDone = false;
    } planInfo;

	struct SRobotInfo {
		uint16_t idx = 0xFFFF;
		float joints[6] = {};             ///< 机械臂实测角(rad)
	} robotInfo;

	// 保留裁判UI使用的视觉信息
	struct SOreTankInfo {
		bool isFoundOreTank = false;
		float_t atti_YAW = 0.0f;
		float_t atti_PITCH = 0.0f;
		float_t atti_ROLL = 0.0f;
		float_t posit_X = 0.0f;
		float_t posit_Y = 0.0f;
		float_t posit_Z = 0.0f;
	};

	struct SUiPointInfo {
		bool isFoundOreTank = false;
		float_t pointPosit_X[5] = {0};
		float_t pointPosit_Y[5] = {0};
	};

  	struct SSysVisionInfo{
		SOreTankInfo oreTank;
		SUiPointInfo uiPoint;
	} visionInfo;

	// 定义视觉系统构造函数
	EAppStatus InitSystem(SSystemInitParam_Base *param) final;

	EAppStatus SendStep(uint16_t step);
	EAppStatus SendAbort();
	SPlanInfo GetPlanInfo() const;
    bool ReadTrajPoint(STrajPoint& point);
    void FinishTrajPoint(uint16_t idx) { finishedIdx_.store(idx); }
    bool IsRecovering() const { return recovering_.load(); }
    bool IsOnline() const { return pVision_ && pVision_->IsOnline(); }
    bool HasRxFault() const { return IsRecovering() || (pVision_ && pVision_->HasRxFault()); }
    bool IsStepActive(uint16_t step) const { return request_.load() == step && !HasRxFault(); }
    bool IsBusy() const { return request_.load() != CDevVision::ID_NULL; }

private:
    static constexpr uint16_t TRAJ_COUNT = 16;
    StaticQueue_t trajQueueControl_{};
    uint8_t trajQueueStorage_[TRAJ_COUNT * sizeof(STrajPoint)] = {};
    QueueHandle_t trajQueue_ = nullptr;

    std::atomic<uint16_t> finishedIdx_{0xFFFF};
    std::atomic<bool> recovering_{false};
    uint32_t faultHeartbeat_ = 0;

    void ClearTraj_();
    void RecoverRx_();

    SPlanInfo snapshot_;
    uint32_t generation_ = 0;

	// 视觉设备指针
	CDevVision *pVision_ = nullptr;
	CModArm *pArm_ = nullptr;

	// 请求从登记起一直保留到完成或失败，打断可覆盖当前请求
	std::atomic<CDevVision::EPackageID> request_{CDevVision::ID_NULL};
	uint32_t lastFeedbackTime_ = 0;
	uint32_t lastPointTime_ = 0;
	bool feedbackPending_ = false;

	void UpdateHandler_() final;

	void HeartbeatHandler_() final;

	void UpdatePlanInfo_();
	void SendRequest_();
	void UpdateRobotInfo_();
	void SendFeedback_();

	EAppStatus UpdateUiPointInfo_();

};

extern CSystemVision SysVision;

} // namespace my_engineer

#endif // SYS_VISION_HPP
