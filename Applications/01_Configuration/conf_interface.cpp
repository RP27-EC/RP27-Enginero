#include "conf_interface.hpp"

namespace my_engineer {
/** @brief 注册三路CAN、USART10和UART7，参数读取配置头文件，不在此重复填写数值。 */
EAppStatus InitAllInterface() {
    static CInfCAN inf_can1;
    if (inf_can1.InitInterface(&CAN1_PARAM) != APP_OK) return APP_ERROR;
    static CInfCAN inf_can2;
    if (inf_can2.InitInterface(&CAN2_PARAM) != APP_OK) return APP_ERROR;
    static CInfCAN inf_can3;
    if (inf_can3.InitInterface(&CAN3_PARAM) != APP_OK) return APP_ERROR;
    static CInfUART inf_uart10;
    if (inf_uart10.InitInterface(&UART10_PARAM) != APP_OK) return APP_ERROR;
    static CInfUART inf_uart7;
    if (inf_uart7.InitInterface(&UART7_PARAM) != APP_OK) return APP_ERROR;
    return APP_OK;
}
} // namespace my_engineer
