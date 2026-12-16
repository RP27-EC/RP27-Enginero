#ifndef CONF_DEVICE_HPP
#define CONF_DEVICE_HPP

#include "mtr/motor.hpp"

namespace my_engineer {

extern CDevMtrM3508 fricMotor_L;
extern CDevMtrM3508 fricMotor_R;
extern CDevMtrM3508 dialMotor;
extern CDevMtrDM_MIT gimbalMotor_Visualyaw;
extern CDevMtrM2006 gimbalMotor_Visualpitch;
extern CDevMtrDM_MIT gimbalMotor_Shootlyaw;
extern CDevMtrDM_MIT gimbalMotor_Shootlpitch;
extern CDevMtrDM_MIT gripperMotor_L;
extern CDevMtrDM_MIT gripperMotor_R;

// 注册设备与 CAN 节点，不启动控制或使能电机。
EAppStatus InitAllDevice();

} // namespace my_engineer

#endif // CONF_DEVICE_HPP