cmake_minimum_required(VERSION 3.20)
project(drone_freertos_fc C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CPU_FLAGS
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-d16
    -mfloat-abi=hard
)

add_executable(${PROJECT_NAME}.elf
    src/main.c
    drivers/hal_bsp.c
    drivers/imu_icm42688.c
    drivers/baro_bmp388.c
    drivers/mag_ist8310.c
    drivers/gps_ublox.c
    drivers/rc_crsf.c
    drivers/esc_dshot.c
    flight/attitude_ekf.c
    flight/notch_filter.c
    flight/pid_controller.c
    flight/mixer_nav.c
    system/flight_fsm.c
    system/telemetry_mavlink.c
    system/blackbox_logger.c
    system/cli_config.c
)

target_include_directories(${PROJECT_NAME}.elf PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/flight
    ${CMAKE_CURRENT_SOURCE_DIR}/system
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/FreeRTOS-Kernel/include
)

target_compile_options(${PROJECT_NAME}.elf PRIVATE
    ${CPU_FLAGS}
    -Wall
    -Wextra
    -Werror=implicit-function-declaration
    -O2
    -ffunction-sections
    -fdata-sections
)

target_link_options(${PROJECT_NAME}.elf PRIVATE
    ${CPU_FLAGS}
    -Wl,--gc-sections
    -Wl,-Map=${PROJECT_NAME}.map
)

target_link_libraries(${PROJECT_NAME}.elf PRIVATE m)
