/** @file sys_gripper.hpp
 * @brief 钩爪系统协调：将板间命令转换为机构命令，再将机构状态转换为0xFB。
 */
#ifndef SYS_GRIPPER_HPP
#define SYS_GRIPPER_HPP
#include "Chassis/mod_gripper.hpp"
#include "Board_Link/sys_board_link.hpp"
namespace my_engineer {
class CSystemGripper {
public:
    EAppStatus Init(CModGripper &module, CSystemBoardLink &boardLink, uint32_t commandTimeoutMs);
    void Start(uint32_t nowMs); ///< 钩爪任务首次运行时执行一次卸力准备。
    void Update(uint32_t nowMs, TickType_t nowTick); ///< 单周期协调，不创建任务或延时。
private:
    CModGripper *module_ = nullptr;
    CSystemBoardLink *boardLink_ = nullptr;
    uint32_t previousTxErrors_=0; ///< 已归集的CAN错误数。
    TickType_t commandTimeout_ = 0; ///< 从conf_gripper唯一参数转换的tick有效期。
};
} // namespace my_engineer
#endif
