cmake_minimum_required(VERSION 3.15)

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)






set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)

project(RM27-Gimbal-Template VERSION 0.1.0 LANGUAGES C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

set(TGTDIR "DM-MC02-keil")
set(MCU -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)
add_compile_options(${MCU} -Wall -fdata-sections -ffunction-sections)
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
add_compile_options($<$<COMPILE_LANGUAGE:ASM>:-x$<SEMICOLON>assembler-with-cpp>)

add_executable(FIRMWARE.elf)
include(Targets/${TGTDIR}/target.cmake)
include(Drivers/Drivers.cmake)
include(Middlewares/Middlewares.cmake)
include(Applications/Applications.cmake)

target_link_options(FIRMWARE.elf PRIVATE ${MCU} --specs=nano.specs
    -T${PROJECT_SOURCE_DIR}/${LINKERSCRIPT}
    -Wl,--gc-sections,--print-memory-usage,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map)
set_property(TARGET FIRMWARE.elf APPEND PROPERTY LINK_DEPENDS
    "${PROJECT_SOURCE_DIR}/${LINKERSCRIPT}")
target_link_libraries(FIRMWARE.elf m)

add_custom_command(TARGET FIRMWARE.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:FIRMWARE.elf> ${PROJECT_BINARY_DIR}/FIRMWARE.hex
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:FIRMWARE.elf> ${PROJECT_BINARY_DIR}/FIRMWARE.bin
    COMMENT "Generating FIRMWARE.hex and FIRMWARE.bin"
    VERBATIM)