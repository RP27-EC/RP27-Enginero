/**
 * @file conf_gripper.hpp
 * @brief 双钩爪配置入口；修改参数请集中编辑conf_gripper.cpp。
 */
#ifndef CONF_GRIPPER_HPP
#define CONF_GRIPPER_HPP
#include "Chassis/mod_gripper.hpp"
namespace my_engineer {
extern const SGripperConfig gripperConfig; ///< 编译期配置，重编译后生效。
extern CModGripper gripperModule;
// 此处只配置机构；优先级和栈统一声明在Tasks/conf_process.hpp。
EAppStatus InitGripper();
} // namespace my_engineer
#endif
