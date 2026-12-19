/** @brief DM-MC02 board startup and motor registration. */
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT.h"
#include "conf_interface.hpp"
#include "conf_device.hpp"
#include "Communication/conf_communication.hpp"
#include "Chassis/conf_gripper.hpp"
#include "Shoot/conf_shoot.hpp"
#include "Gimbal/conf_gimbal.hpp"
#include "System/conf_system.hpp"
#include "Tasks/conf_process.hpp"

extern "C" {
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
}

int main() {
    SCB_EnableICache();
#ifdef rp_USE_DCACHE
    SCB_EnableDCache();
#endif
    HAL_Init();
    SystemClock_Config();
    PeriphCommonClock_Config();

    // Preserve the original board's enabled peripheral initialization.
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_ADC3_Init();
    MX_TIM3_Init();
    MX_TIM12_Init();
    MX_SPI2_Init();
    MX_SPI6_Init();
    MX_UART5_Init();
    MX_UART7_Init();
    MX_USART1_UART_Init();
    MX_USART10_UART_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    MX_FDCAN3_Init();
    MX_USB_DEVICE_Init();
    SEGGER_RTT_Init();

    // Configure interfaces/devices/modules/systems, then create tasks in one place.
    if (my_engineer::InitAllInterface() != my_engineer::APP_OK ||
        my_engineer::InitAllDevice() != my_engineer::APP_OK ||
        my_engineer::InitCommunication() != my_engineer::APP_OK ||
        my_engineer::InitGripper() != my_engineer::APP_OK ||
        my_engineer::InitShoot() != my_engineer::APP_OK ||
        my_engineer::InitGimbal() != my_engineer::APP_OK ||
        my_engineer::InitAllSystem() != my_engineer::APP_OK ||
        my_engineer::InitProcess() != my_engineer::APP_OK) {
        Error_Handler();
    }

    // USART10 starts in the receive task after the scheduler starts.
    vTaskStartScheduler();
    Error_Handler();
    return -1;
}
