/** @file sys_shoot.hpp @brief 发射机构与主板USART10之间的协调，CAN电流唯一汇总发送者。 */
#pragma once
#include "Shoot/mod_shoot.hpp"
#include "Board_Link/sys_board_link.hpp"
#include "mtr/mtr_m3508.hpp"
namespace my_engineer {
class CSystemShoot {
public:
    struct SInfo {
        bool commandValid = false, refereeValid = false, enable = false, feedMode = false, fireAllowed = false;
        bool heatAllowed = false; ///< 裁判包有效且主板剩余热量严格大于config门槛；不影响摩擦轮开轮。
        uint16_t remainingHeat = 0; ///< 最近主板报告的剩余热量原值；过期仍保留观察，但heatAllowed为false。
        uint16_t coolingRate = 0; ///< 主板报告的冷却速率，仅观察，不参与本地热量估算。
        uint8_t allowedShootCount = 0; ///< 主板报告的允许发弹数，必须大于0才能接纳单发。
        bool online[3]{}; ///< 左轮/右轮/拨盘在线，必须已收到首帧且未超时。
        bool masterOnline=false,headPresent=false,headConfirming=false,calibrationAttempted=false;
        bool ready = false; ///< 正常就绪或500ms卸力解除后的新请求许可，不代表拨盘正在输出。
        float wheelRpm[2]{}; ///< 方向归一化的摩擦轮转速rpm。
        ShootSpeedFeedback shot{}; ///< 本地弹速变化事件；sequence只在有效弹速值变化时增加。
        uint32_t newSpeedSamples = 0, duplicateSpeedPackets = 0, invalidSpeedPackets = 0;
        uint32_t taskCycles = 0, lastUpdateMs = 0, txErrors = 0;
        EAppStatus lastTxStatus = APP_RESET;
    } info;
    /**
     * @brief 绑定发射机构、板间链路和三台M3508设备。
     * @details 保存已注册对象并建立唯一的CAN 0x200发送节点；要求三台电机位于同一CAN接口，不创建新电机或任务。
     * @return 绑定成功返回APP_OK；重复初始化或CAN接口不一致返回APP_ERROR。
     */
    EAppStatus Init(CModFriction &, CModDial &, CSystemBoardLink &, CDevMtrM3508 &, CDevMtrM3508 &, CDevMtrM3508 &);
    /**
     * @brief 建立发射任务启动基准并发送零电流。
     * @details 先消费当前上升沿计数，再为三个电机提交全零0x200帧；不执行已有命令对应的发射。
     */
    void Start(); ///< 调度器启动后首次运行发送全零，不产生发射动作。
    /**
     * @brief 完成一次主板命令与发射机构之间的协调。
     * @details 取得命令及电机快照后重新读取时钟，检查有效期与主板热量门槛，逐包识别新弹速，调用机构控制并汇总电流及0xFD反馈；由发射任务每1ms调用。
     * @param nowMs 调用时的HAL毫秒时刻；取得反馈快照后内部重新读取，用于处理任务抢占。
     * @param nowTick 调用时的FreeRTOS节拍；取得快照后内部刷新，用于控制包和裁判包有效期判断。
     */
    void Update(uint32_t nowMs, TickType_t nowTick);
private:
    CModFriction *friction_ = nullptr;
    CModDial *dial_ = nullptr;
    CSystemBoardLink *link_ = nullptr;
    CDevMtrM3508 *motors_[3]{};
    CInfCAN::CCanTxNode tx_;
    float previousSpeed_ = 0;
    bool speedSeen_ = false,headTiming_=false,previousEnable_=false,previousMaster_=false;
    uint32_t headSince_=0,lastSafetyEpoch_=0,lastLauncherEpoch_=0,lastDialSequence_=0,lastDialFrameMs_=0;
    uint32_t previousFrictionBlocks_[2]{}; ///< 已归集的左右轮持续堵转事件数。
    uint32_t previousJam_=0,previousRetryOK_=0,previousRetryFailed_=0,previousHoldJam_=0,previousHomeFailed_=0;
    /**
     * @brief 在同一CAN帧中提交三个发射电机的电流。
     * @details left/right/dial单位为M3508电流原始码；按设备ID填槽，未使用槽位置0，记录实际提交结果及累计失败数。
     */
    void SubmitCurrents(int16_t left, int16_t right, int16_t dial);
};
} // namespace my_engineer
