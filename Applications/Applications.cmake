# Keep the original layer structure; empty layers are ready for future sources.
set(APPLICATION_LAYERS
    00_Algorithm
    01_Configuration
    02_Interface
    03_Device
    04_Module
    05_System)

foreach(LAYER IN LISTS APPLICATION_LAYERS)
    target_include_directories(FIRMWARE.elf PRIVATE "Applications/${LAYER}/Include")
    file(GLOB_RECURSE LAYER_SOURCES CONFIGURE_DEPENDS
        "Applications/${LAYER}/*.c"
        "Applications/${LAYER}/*.cpp")
    target_sources(FIRMWARE.elf PRIVATE ${LAYER_SOURCES})
endforeach()
target_include_directories(FIRMWARE.elf PRIVATE "Applications/04_Module/Communication")
