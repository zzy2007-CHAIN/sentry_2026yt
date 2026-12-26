cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME sentry_yt2026)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        BSP/can/bsp_can.cpp
        BSP/can/bsp_can.h
        BSP/config/config.h
        BSP/usb/bsp_usb.cpp
        BSP/adc/bsp_adc.cpp
        BSP/dwt/bsp_dwt.cpp
        BSP/gpio/bsp_gpio.cpp
        BSP/power/bsp_power.cpp
        BSP/pwm/bsp_pwm.c
        BSP/usart/bsp_usart.cpp
        # modules/DR16/DR16.c # DR16 暂停使用，保留原文件供恢复。
        modules/algorithm/Filter/EKF/EKF.c
        modules/algorithm/Filter/Kalman/Kalman_Filter.c
        modules/Math/basic_math.cpp
        task/task.cpp
        task/task.h
        application/cmd/robot_cmd/robot_cmd.h
        modules/algorithm/BMI088/BMI088.cpp
        modules/algorithm/BMI088/INS_Task.cpp
        modules/algorithm/Filter/LPF/LPF.c
        modules/can_comm/can_comm.h
        modules/can_comm/can_comm.cpp
        modules/daemon/Daemon.cpp
        modules/motor/DJImotor/DJI.cpp
        modules/motor/motor_def.h
        modules/algorithm/CRC/crc8.c
        modules/USB_TX/seasky_protocol.c
        modules/USB_TX/USB_GPS.c
        application/cmd/robot_def.h
        application/gimbal/Dyaw/Dyaw.cpp
        application/cmd/comm/robot_angle_protocol.h
        application/cmd/comm/robot_comm.cpp
        modules/message_center/message_center.cpp
        modules/motor/DMmotor/DM4310/DM4310.cpp
        modules/algorithm/Filter/Kalman/arm_matrix_port.c
        modules/algorithm/Math/basic_math.cpp
        modules/algorithm/pid/pid.cpp
        tests/usb_gps/test_usb_gps.c
        application/gimbal/Xyaw/Xyaw.cpp
        application/gimbal/Xyaw/Xyaw.h
        application/shoot/shoot.cpp
        application/shoot/shoot.h
        application/gimbal/Dpicth/Dpicth.cpp
        application/gimbal/Dpicth/Dpicth.h
        application/gimbal/Xpicth/Xpicth.cpp
        application/gimbal/Xpicth/Xpicth.h
        application/boost/boost.cpp
        application/boost/boost.h
        application/fold/fold.cpp
        application/fold/fold.h
        modules/i6x/i6x.hpp
        modules/i6x/i6xconfig.hpp
        application/i6x_control/i6x_control.hpp
        modules/homemade_imu/HOMEMADE_IMU.cpp
        modules/homemade_imu/HOMEMADE_IMU.hpp
        modules/homemade_imu/imu_task.cpp
        modules/homemade_imu/imu_task.h
)
# Project files omitted from the original source list.
target_compile_features(${CMAKE_PROJECT_NAME} PRIVATE cxx_std_17)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    "application/cmd/comm/robot_comm.h"
    "application/cmd/robot_cmd/robot_cmd.cpp"
    "application/cmd/robot_cmd/robot_cmd.h"
    "application/gimbal/Dyaw/Dyaw.h"
    "BSP/adc/bsp_adc.h"
    "BSP/dwt/bsp_dwt.h"
    "BSP/gpio/bsp_gpio.h"
    "BSP/power/bsp_power.h"
    "BSP/pwm/bsp_pwm.h"
    "BSP/spi/bsp_spi.cpp"
    "BSP/spi/bsp_spi.h"
    "BSP/usart/bsp_usart.h"
    "BSP/usb/bsp_usb.h"
    "Core/Inc/adc.h"
    "Core/Inc/dma.h"
    "Core/Inc/fdcan.h"
    "Core/Inc/FreeRTOSConfig.h"
    "Core/Inc/gpio.h"
    "Core/Inc/i2c.h"
    "Core/Inc/main.h"
    "Core/Inc/octospi.h"
    "Core/Inc/spi.h"
    "Core/Inc/stm32h7xx_hal_conf.h"
    "Core/Inc/stm32h7xx_it.h"
    "Core/Inc/tim.h"
    "Core/Inc/usart.h"
    "modules/algorithm/BMI088/BMI088_reg.h"
    "modules/algorithm/BMI088/BMI088.h"
    "modules/algorithm/BMI088/INS_Task.h"
    "modules/algorithm/CRC/crc16.c"
    "modules/algorithm/CRC/crc16.h"
    "modules/algorithm/CRC/crc8.h"
    "modules/algorithm/Filter/EKF/EKF.h"
    "modules/algorithm/Filter/Kalman/Kalman_Filter.h"
    "modules/algorithm/Filter/LPF/LPF.h"
    "modules/algorithm/Math/basic_math.h"
    "modules/algorithm/pid/pid.h"
    "modules/algorithm/Ring Buffer/circal_buffer.c"
    "modules/algorithm/Ring Buffer/circal_buffer.h"
    "modules/daemon/Daemon.h"
    # "modules/DR16/DR16.h" # DR16 原代码保留为注释。
    # "modules/DR16/remote.c" # DR16 暂停使用。
    # "modules/DR16/remote.h"
    "modules/Math/basic_math.h"
    "modules/message_center/message_center.h"
    "modules/motor/DJImotor/DJI.h"
    "modules/motor/DMmotor/DM4310/DM4310.h"
    "modules/motor/DMmotor/DM4340/DM4340.cpp"
    "modules/motor/DMmotor/DM4340/DM4340.h"
    "modules/USB_TX/seasky_protocol.h"
    "modules/USB_TX/USB_GPS.h"
    "modules/vofa/vofa.cpp"
    "modules/vofa/vofa.h"
    "USB_DEVICE/App/usb_device.h"
    "USB_DEVICE/App/usbd_cdc_if.h"
    "USB_DEVICE/App/usbd_desc.h"
    "USB_DEVICE/Target/usbd_conf.h"
)

# Retain legacy/alternative implementations for browsing without linking duplicates.
set_source_files_properties(
    "modules/BMI088/BMI088.cpp"
    "modules/BMI088/INS_Task.cpp"
    "modules/Math/basic_math.cpp"
        "modules/algorithm/Filter/Kalman/arm_matrix_port.c"
    "tests/usb_gps/test_usb_gps.c"
    PROPERTIES HEADER_FILE_ONLY TRUE
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/modules/motor/DMmotor/DM4310"
    "${CMAKE_CURRENT_SOURCE_DIR}/modules/vofa"
    "${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/Ring Buffer"
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Middlewares/ST/ARM/DSP/Src/MatrixFunctions/arm_mat_init_f32.c
    Middlewares/ST/ARM/DSP/Src/MatrixFunctions/arm_mat_add_f32.c
    Middlewares/ST/ARM/DSP/Src/MatrixFunctions/arm_mat_sub_f32.c
    Middlewares/ST/ARM/DSP/Src/MatrixFunctions/arm_mat_mult_f32.c
    Middlewares/ST/ARM/DSP/Src/MatrixFunctions/arm_mat_trans_f32.c
    Middlewares/ST/ARM/DSP/Src/MatrixFunctions/arm_mat_inverse_f32.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/task
        ${CMAKE_CURRENT_SOURCE_DIR}/application/fold
        ${CMAKE_CURRENT_SOURCE_DIR}/application/boost
        ${CMAKE_CURRENT_SOURCE_DIR}/application/shoot
        ${CMAKE_CURRENT_SOURCE_DIR}/application/i6x_control
        ${CMAKE_CURRENT_SOURCE_DIR}/application/cmd/robot_cmd
        ${CMAKE_CURRENT_SOURCE_DIR}/application/cmd/comm
        ${CMAKE_CURRENT_SOURCE_DIR}/application/cmd
        ${CMAKE_CURRENT_SOURCE_DIR}/application/gimbal/Dyaw
        ${CMAKE_CURRENT_SOURCE_DIR}/application/gimbal/Xyaw
        ${CMAKE_CURRENT_SOURCE_DIR}/application/gimbal/Dpicth
        ${CMAKE_CURRENT_SOURCE_DIR}/application/gimbal/Xpicth


        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/can
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/dwt
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/usart
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/adc
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/spi
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/power
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/usb
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/config
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/pwm

        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/BMI088
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/Filter/EKF
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/Filter/Kalman
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm//Filter/LPF
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/Math
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/pid
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/daemon
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/can_comm
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/motor/DMmotor/DM4310
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/motor/DMmotor/DM4340
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/motor/DJImotor
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/motor
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/algorithm/CRC
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/USB_TX
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/message_center
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/i6x
        ${CMAKE_CURRENT_SOURCE_DIR}/modules/homemade_imu





)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
