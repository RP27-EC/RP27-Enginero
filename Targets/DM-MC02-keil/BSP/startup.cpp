/** @brief DM-MC02 board startup without robot application logic. */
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

    // No device instances, control tasks or periodic command transmission.
    vTaskStartScheduler();
    Error_Handler();
    return -1;
}