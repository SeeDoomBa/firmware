# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

#ADD RTOS

set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/Community-Supported-Ports/GCC/RP2350_ARM_NTZ/FreeRTOS_Kernel_import.cmake)


project(main C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(main src/main.c )

pico_set_program_name(main "main")
pico_set_program_version(main "0.1")

# Generate PIO header
#pico_generate_pio_header(main ${CMAKE_CURRENT_LIST_DIR}/src/blink.pio)

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(main 0)
pico_enable_stdio_usb(main 1)

# Add the standard library to the build
target_link_libraries(main
        pico_stdlib)

# Add the standard include files to the build
target_include_directories(main PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/src
        ${CMAKE_CURRENT_LIST_DIR}/conf
)

# Add any user requested libraries
target_link_libraries(main
        hardware_pio
        FreeRTOS-Kernel
        FreeRTOS-Kernel-Heap4
        sensors
        actuators
        mission
        app
        pico_cyw43_arch_lwip_sys_freertos   # Wi-Fi + lwIP sockets for the HMI (was pico_cyw43_arch_none)
        )
# CYW43 worker on core 0 with the hmi task, away from the control tasks on core 1
target_compile_definitions(main PRIVATE ASYNC_CONTEXT_DEFAULT_FREERTOS_TASK_CORE_AFFINITY=1)

pico_add_extra_outputs(main)


# ---- Sensor drivers (shared by app and tests) ----
file(GLOB SENSOR_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/src/sensors/*.c)
add_library(sensors INTERFACE)
if(SENSOR_SOURCES)
    target_sources(sensors INTERFACE ${SENSOR_SOURCES})
endif()
target_include_directories(sensors INTERFACE ${CMAKE_CURRENT_LIST_DIR}/src/sensors)
target_link_libraries(sensors INTERFACE pico_stdlib hardware_i2c hardware_pio hardware_clocks
        hardware_flash pico_flash   # battery_log.c: charge count kept in flash
        FreeRTOS-Kernel)
target_compile_definitions(sensors INTERFACE PICO_MAX_SHARED_IRQ_HANDLERS=12)

# PIO programs: src/sensors/foo.pio -> generated foo.pio.h, usable by every sensor driver
file(GLOB SENSOR_PIO CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/src/sensors/*.pio)
foreach(pio ${SENSOR_PIO})
    pico_generate_pio_header(sensors ${pio})
endforeach()

# ---- Actuator drivers (shared by app and tests) ----
file(GLOB ACTUATOR_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/src/actuators/*.c)
add_library(actuators INTERFACE)
if(ACTUATOR_SOURCES)
    target_sources(actuators INTERFACE ${ACTUATOR_SOURCES})
endif()
target_include_directories(actuators INTERFACE ${CMAKE_CURRENT_LIST_DIR}/src/actuators)
target_link_libraries(actuators INTERFACE pico_stdlib hardware_pwm hardware_adc hardware_clocks hardware_i2c
        sensors   # motor/spike/loadcell use ads1115, i2c_bus, encoder
        FreeRTOS-Kernel)

# ---- Mission: GRAFCET charts ----
file(GLOB MISSION_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/src/mission/*.c)
add_library(mission INTERFACE)
if(MISSION_SOURCES)
    target_sources(mission INTERFACE ${MISSION_SOURCES})
endif()
target_include_directories(mission INTERFACE ${CMAKE_CURRENT_LIST_DIR}/src/mission)
target_link_libraries(mission INTERFACE pico_stdlib sensors actuators FreeRTOS-Kernel)

# ---- Apps: HMI web server (Wi-Fi AP + page + WebSocket) and logger (main only) ----
file(GLOB APP_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/src/app/*.c)
# web/seedoomba_hmi.html -> hmi_page.c (C array in flash). Editing the page re-runs
# CMake on the next build, which writes hmi_page.c again.
set(HMI_HTML   ${CMAKE_CURRENT_LIST_DIR}/web/seedoomba_hmi.html)
set(HMI_PAGE_C ${CMAKE_CURRENT_BINARY_DIR}/hmi_page.c)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${HMI_HTML})
file(READ ${HMI_HTML} HMI_HEX HEX)
string(LENGTH "${HMI_HEX}" HMI_LEN)
math(EXPR HMI_LEN "${HMI_LEN} / 2")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," HMI_HEX "${HMI_HEX}")
file(WRITE ${HMI_PAGE_C}.tmp "const unsigned char hmi_page[] = {${HMI_HEX}};\nconst unsigned int hmi_page_len = ${HMI_LEN};\n")
configure_file(${HMI_PAGE_C}.tmp ${HMI_PAGE_C} COPYONLY)   # rewritten only if the page changed
add_library(app INTERFACE)
target_sources(app INTERFACE ${APP_SOURCES} ${HMI_PAGE_C})
target_include_directories(app INTERFACE ${CMAKE_CURRENT_LIST_DIR}/src/app)
target_link_libraries(app INTERFACE pico_stdlib sensors actuators FreeRTOS-Kernel
        pico_cyw43_arch_lwip_sys_freertos)   # lwipopts.h is in conf/

# ---- One test firmware per tests/test_*.c ----
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_LIST_DIR}/tests/test_*.c)
foreach(src ${TEST_SOURCES})
    get_filename_component(name ${src} NAME_WE)   # tests/test_bme280.c -> test_bme280
    add_executable(${name} EXCLUDE_FROM_ALL ${src})
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/src
        ${CMAKE_CURRENT_LIST_DIR}/conf
    )
    target_link_libraries(${name}
        actuators
        sensors
        FreeRTOS-Kernel-Heap4
    )
    if(name STREQUAL "test_hmi")   # Wi-Fi HMI test: the HMI app + lwIP, no motor task
        # No mission: test_hmi defines its own hmi_mission_command(), and the
        # mission's would clash with it (multiple definition).
        target_link_libraries(${name} app pico_cyw43_arch_lwip_sys_freertos)
        target_compile_definitions(${name} PRIVATE HMI_ABORT_STOPS_MOTORS=0 HMI_DEBUG=1 HMI_WAIT_USB_MS=10000
            ASYNC_CONTEXT_DEFAULT_FREERTOS_TASK_CORE_AFFINITY=1)
    else()
        target_link_libraries(${name} mission pico_cyw43_arch_none)   # LED only
    endif()
    pico_enable_stdio_uart(${name} 0)
    pico_enable_stdio_usb(${name} 1)
    pico_add_extra_outputs(${name})
endforeach()