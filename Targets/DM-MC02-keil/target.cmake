add_compile_definitions(USE_HAL_DRIVER STM32H723xx)
include_directories(
    Targets/${TGTDIR}/BSP
    Targets/${TGTDIR}/Core/Inc
    Targets/${TGTDIR}/USB_DEVICE/App
    Targets/${TGTDIR}/USB_DEVICE/Target
    Targets/${TGTDIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Targets/${TGTDIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc)

file(GLOB BSP_SRC CONFIGURE_DEPENDS Targets/${TGTDIR}/BSP/*.c Targets/${TGTDIR}/BSP/*.cpp)
file(GLOB CORE_SRC CONFIGURE_DEPENDS Targets/${TGTDIR}/Core/Src/*.c)
file(GLOB STARTUP_SRC Targets/${TGTDIR}/Core/Startup/*.s)
file(GLOB_RECURSE USB_SRC CONFIGURE_DEPENDS
    Targets/${TGTDIR}/USB_DEVICE/*.c
    Targets/${TGTDIR}/Middlewares/ST/*.c)
target_sources(FIRMWARE.elf PRIVATE ${BSP_SRC} ${CORE_SRC} ${STARTUP_SRC} ${USB_SRC})

set(LINKERSCRIPT Targets/${TGTDIR}/STM32H723VGTX_FLASH.ld)
set(FREERTOS_CONFIG_FILE_DIRECTORY "${PROJECT_SOURCE_DIR}/Targets/${TGTDIR}/BSP" CACHE STRING "FreeRTOS configuration")
set(FREERTOS_PORT GCC_ARM_CM7 CACHE STRING "FreeRTOS port")