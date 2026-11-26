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
set(CMAKE_PROJECT_NAME TCC_Firmware)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

option(SYSVIEW_ENABLE "Compila o SEGGER SystemView (profiling via RTT)" ON)
if(SYSVIEW_ENABLE)
    target_include_directories(stm32cubemx INTERFACE
        Middlewares/SEGGER_RTT/RTT
        Middlewares/SEGGER_RTT/Config
        Middlewares/SEGGER_SYSVIEW/SEGGER
        Middlewares/SEGGER_SYSVIEW/SYSVIEW
        Middlewares/SEGGER_SYSVIEW/Config
        Middlewares/SEGGER_SYSVIEW/FreeRTOS
    )
    target_compile_definitions(stm32cubemx INTERFACE SYSVIEW_ENABLE=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Middlewares/SEGGER_RTT/RTT/SEGGER_RTT_ASM_ARMv7M.S
        Middlewares/SEGGER_SYSVIEW/SYSVIEW/SEGGER_SYSVIEW.c
        Middlewares/SEGGER_SYSVIEW/FreeRTOS/SEGGER_SYSVIEW_FreeRTOS.c
        Core/Src/sysview.c
    )
endif()

target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Middlewares/SEGGER_RTT/RTT/SEGGER_RTT.c
    Middlewares/SEGGER_RTT/RTT/SEGGER_RTT_printf.c
    App/bench_debug.c
    App/app_boot.c
    App/app_task.c
    App/app.c
    Core/Src/telemetry.c
    Core/Src/pwm.c
    Core/Src/drv8301.c
    Core/Src/sensor_data.c
    Core/Src/ntc.c
    Core/Src/encoder.c
    Core/Src/encoder_angle.c
    Core/Src/velocity_pll.c
    Core/Src/foc.c
    Core/Src/openloop_vf.c
    Core/Src/rtt_transport.c
    Core/Src/state_machine.c
    Core/Src/protections.c
    Core/Src/motor_calib.c
    Core/Src/pi.c
    Core/Src/current_loop.c
    Core/Src/current_profile.c
    Core/Src/step_capture.c
    Core/Src/speed_capture.c
    Core/Src/brake.c
    Core/Src/speed_loop.c
    Core/Src/fuzzy.c
    Core/Src/fuzzy_table.c
    Core/Src/speed_profile.c
    Drivers/CMSIS/DSP/Source/ControllerFunctions/arm_sin_cos_f32.c
    Drivers/CMSIS/DSP/Source/CommonTables/arm_common_tables.c
)

option(CONTROL_LOOP_O2 "Compila os arquivos do laco de controle com -O2 tambem no Debug" ON)
if(CONTROL_LOOP_O2)
    set_source_files_properties(
        Core/Src/foc.c
        Core/Src/sensor_data.c
        Core/Src/encoder.c
        Core/Src/encoder_angle.c
        Core/Src/velocity_pll.c
        Core/Src/pi.c
        Core/Src/current_loop.c
        Core/Src/speed_loop.c
        Core/Src/fuzzy.c
        Core/Src/fuzzy_table.c
        Core/Src/speed_profile.c
        Core/Src/current_profile.c
        Core/Src/step_capture.c
        Core/Src/speed_capture.c
        Core/Src/brake.c
        Core/Src/pwm.c
        Core/Src/openloop_vf.c
        Core/Src/motor_calib.c
        Drivers/CMSIS/DSP/Source/ControllerFunctions/arm_sin_cos_f32.c
        PROPERTIES COMPILE_OPTIONS "-O2")
    set_source_files_properties(
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
        DIRECTORY cmake/stm32cubemx
        PROPERTIES COMPILE_OPTIONS "-O2")
endif()

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    App
    Middlewares/SEGGER_RTT/RTT
    Middlewares/SEGGER_RTT/Config
    Drivers/CMSIS/DSP/Include
    Drivers/CMSIS/DSP/PrivateInclude
)

foreach(_v VEL_PLL_BW VEL_PLL_FF_BW VEL_PLL_FF_HP_HZ VEL_PLL_FF_J)
    if(NOT "${${_v}}" STREQUAL "" AND NOT "${${_v}}" MATCHES "[.eE]")
        set(${_v} "${${_v}}.0")
    endif()
endforeach()

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<OR:$<BOOL:${ENCODER_CALIB}>,$<BOOL:${ENCODER_CALIB_CHECK}>>:FOC_RUN_MODE=0>
    $<$<OR:$<BOOL:${ENCODER_CALIB}>,$<BOOL:${ENCODER_CALIB_CHECK}>>:OPENLOOP_VF_HOLD_DURATION_S=8.0f>
    $<$<BOOL:${ENCODER_CALIB}>:ENCODER_ANGLE_COMP_ENABLE=0>
    $<$<OR:$<BOOL:${ENCODER_CALIB}>,$<BOOL:${ENCODER_CALIB_CHECK}>>:MOTOR_CALIB_ENCODER_OFFSET_FIXED=0>
    $<$<OR:$<BOOL:${ENCODER_CALIB}>,$<BOOL:${ENCODER_CALIB_CHECK}>,$<BOOL:${MOTOR_CALIB_RUN}>>:STATE_MACHINE_CALIB_ON_RUN=1>
    $<$<BOOL:${MOTOR_CALIB_TARGET_A}>:MOTOR_CALIB_TARGET_CURRENT_A=${MOTOR_CALIB_TARGET_A}f>
    $<$<BOOL:${MOTOR_CALIB_RS_TICKS}>:MOTOR_CALIB_RS_DURATION_TICKS=${MOTOR_CALIB_RS_TICKS}u>
    $<$<BOOL:${MOTOR_CALIB_RS_AXIS}>:MOTOR_CALIB_RS_AXIS=${MOTOR_CALIB_RS_AXIS}>
    $<$<BOOL:${MOTOR_CALIB_LDQ}>:MOTOR_CALIB_LDQ_TEST=1>
    $<$<BOOL:${MOTOR_CALIB_LDQ}>:STATE_MACHINE_CALIB_ONLY=1>
    $<$<BOOL:${MOTOR_CALIB_LDQ}>:STATE_MACHINE_CALIBRATION_TIMEOUT_TICKS=30000u>
    $<$<BOOL:${LDLQ_TEST}>:CURRENT_PROFILE_MODE=CURRENT_PROFILE_LDLQ>
    $<$<BOOL:${INERTIA_TEST}>:CURRENT_PROFILE_MODE=CURRENT_PROFILE_INERTIA>
    $<$<BOOL:${INERTIA_ACCEL_TICKS}>:CURRENT_PROFILE_INERTIA_ACCEL_TICKS=${INERTIA_ACCEL_TICKS}u>
    $<$<BOOL:${INERTIA_COAST_TICKS}>:CURRENT_PROFILE_INERTIA_COAST_TICKS=${INERTIA_COAST_TICKS}u>
    $<$<BOOL:${TELEMETRY_BURST}>:APP_TASK_TELEMETRY_BURST=${TELEMETRY_BURST}u>
    $<$<BOOL:${SPEED_STEP}>:FOC_RUN_MODE=2>
    $<$<BOOL:${SPEED_STEP}>:SPEED_PROFILE_MODE=SPEED_PROFILE_${SPEED_STEP}>
    $<$<BOOL:${SPEED_IQ_MAX}>:SPEED_LOOP_IQ_MAX_A=${SPEED_IQ_MAX}f>
    $<$<BOOL:${SPEED_FC_HZ}>:SPEED_LOOP_FC_HZ=${SPEED_FC_HZ}f>
    $<$<BOOL:${SPEED_LARGE_RADS}>:SPEED_PROFILE_LARGE_RADS=${SPEED_LARGE_RADS}f>
    $<$<BOOL:${VEL_LPF_POLES}>:ENCODER_ANGLE_RUN_VELOCITY_LPF_POLES=${VEL_LPF_POLES}>
    $<$<BOOL:${VEL_LPF_ALPHA}>:ENCODER_ANGLE_RUN_VELOCITY_LPF_ALPHA=${VEL_LPF_ALPHA}f>
    $<$<BOOL:${VEL_LPF_COMPARE}>:SPEED_PROFILE_LPF_COMPARE=1>
    $<$<BOOL:${VEL_PLL_COMPARE}>:FOC_VELOCITY_PLL_COMPARE=1>
    $<$<BOOL:${VEL_PLL_COMPARE}>:SPEED_PROFILE_PASSES=5>
    $<$<BOOL:${VEL_PLL_COMPARE}>:SPEED_CAPTURE_ENABLE=1>
    $<$<BOOL:${VEL_PLL_COMPARE}>:SPEED_PROFILE_PAUSE_TICKS=72000u>
    $<$<BOOL:${VEL_PLL_COMPARE}>:STATE_MACHINE_RUN_TIMEOUT_TICKS=80000u>
    $<$<BOOL:${SPEED_PROTOCOL}>:FOC_CONTROLLER_COMPARE=1>
    $<$<BOOL:${SPEED_PROTOCOL}>:SPEED_PROFILE_PASSES=4>
    $<$<BOOL:${SPEED_PROTOCOL}>:STATE_MACHINE_RUN_TIMEOUT_TICKS=30000u>
    $<$<OR:$<BOOL:${SPEED_PROTOCOL}>,$<BOOL:${SPEED_FLUX_ALTERNATE}>>:MOTOR_CALIB_DEBUG_REPEAT_COUNT=$<IF:$<BOOL:${SPEED_PROTOCOL_RUNS}>,${SPEED_PROTOCOL_RUNS},10>u>
    $<$<OR:$<BOOL:${SPEED_PROTOCOL}>,$<BOOL:${SPEED_FLUX_ALTERNATE}>>:MOTOR_CALIB_DEBUG_REPEAT_INTERVAL_TICKS=$<IF:$<BOOL:${SPEED_PROTOCOL_REST_MS}>,${SPEED_PROTOCOL_REST_MS},5000>u>
    $<$<BOOL:${SPEED_FLUX_SCALE}>:FOC_PLANT_FLUX_SCALE=${SPEED_FLUX_SCALE}f>
    $<$<BOOL:${SPEED_FLUX_ALTERNATE}>:SPEED_LOOP_FLUX_ALTERNATE=1>
    $<$<BOOL:${SPEED_FLUX_ALT_STEPS}>:SPEED_LOOP_FLUX_ALT_STEPS=${SPEED_FLUX_ALT_STEPS}>
    $<$<NOT:$<STREQUAL:${SPEED_CONTROLLER},>>:SPEED_LOOP_CONTROLLER=${SPEED_CONTROLLER}>
    $<$<NOT:$<STREQUAL:${VEL_SOURCE},>>:ENCODER_VELOCITY_SOURCE=${VEL_SOURCE}>
    $<$<BOOL:${VEL_PLL_BW}>:VELOCITY_PLL_BW_RADS=${VEL_PLL_BW}f>
    $<$<BOOL:${VEL_PLL_FF_BW}>:VELOCITY_PLL_FF_BW_RADS=${VEL_PLL_FF_BW}f>
    $<$<NOT:$<STREQUAL:${VEL_PLL_FF_HP_HZ},>>:VELOCITY_PLL_FF_HP_HZ=${VEL_PLL_FF_HP_HZ}f>
    $<$<BOOL:${VEL_PLL_FF_J}>:ENCODER_PLL_FF_INERTIA_KGM2=${VEL_PLL_FF_J}f>
    $<$<BOOL:${ENCODER_OVERSAMPLE}>:ENCODER_OVERSAMPLE=${ENCODER_OVERSAMPLE}>
    $<$<BOOL:${ENCODER_BURST_USE_LAST}>:ENCODER_BURST_USE_LAST=1>
    $<$<BOOL:${ENCODER_JITTER_TEST}>:ENCODER_JITTER_TEST=1>
    $<$<BOOL:${ENCODER_NOISE_TEST}>:CURRENT_PROFILE_MODE=CURRENT_PROFILE_SUSTAIN>
    $<$<BOOL:${ENCODER_NOISE_TEST}>:CURRENT_PROFILE_SUSTAIN_IQ_A=0.0f>
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    m
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

set(CALIBRATION_CSV "" CACHE FILEPATH
    "CSV de telemetria para os alvos de calibracao")
set(CALIBRATION_ARCHIVE "${CMAKE_SOURCE_DIR}/calibration_output" CACHE PATH
    "Diretorio para arquivar resultados de calibracao")
set(INERTIA_LABEL "sem-pneu" CACHE STRING
    "Texto no nome das rodadas do alvo inertia_fit")

add_custom_target(encoder_comp_fit
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CALIBRATION_ARCHIVE}"
    COMMAND python3 -I tools/encoder_comp_fit.py
            --archive "${CALIBRATION_ARCHIVE}" "${CALIBRATION_CSV}"
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" USES_TERMINAL VERBATIM)
add_custom_target(encoder_comp_check
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CALIBRATION_ARCHIVE}"
    COMMAND python3 -I tools/encoder_comp_fit.py --check
            --archive "${CALIBRATION_ARCHIVE}" "${CALIBRATION_CSV}"
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" USES_TERMINAL VERBATIM)
add_custom_target(inertia_fit
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CALIBRATION_ARCHIVE}"
    COMMAND python3 -I tools/inertia_fit.py --half-window 0.01
            --round "${CALIBRATION_ARCHIVE}" --label "${INERTIA_LABEL}"
            "${CALIBRATION_CSV}"
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" USES_TERMINAL VERBATIM)
