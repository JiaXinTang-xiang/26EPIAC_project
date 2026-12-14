target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Application/Start_task.c
    Application/tx_service.c
    Application/rx_service.c
    Application/health_monitor.c
    Application/health_control.c
    Application/health_platform.c
    Application/app_init.c

    Control/Actuator/motor_service.c
    Control/Arm/Arm_control.c
    Control/Chassis/Chassis_control.c
    Control/Command/Command_control.c
    Control/Command/Command_Pro.c
    Control/Command/command_action_common.c
    Control/Command/command_action_claw.c
    Control/Command/command_action_place.c
    Control/Command/command_action_pick.c
    Control/Command/command_action_ring.c
    Control/Command/command_action_transfer.c
    Control/Command/command_action_combo.c
    Control/Steer/Steer_control.c
    Control/Localization/localization.c
    Control/Localization/localization_math.c
    Control/Mission/mission_parser.c
    Control/Mission/mission_area_action_runner.c
    Control/Mission/mission_area_common.c
    Control/Mission/mission_area_qr.c
    Control/Mission/mission_area_raw.c
    Control/Mission/mission_area_rough.c
    Control/Mission/mission_area_storage.c
    Control/Mission/mission_area_ring.c
    Control/Mission/ring_target_mapper.c
    Control/Mission/mission_trajectory.c
    Control/Mission/mission_route.c
    Control/Mission/mission_route_field_navigation.c
    Control/Mission/mission_route_protocol.c
    Control/Mission/mission_route_runtime.c
    Control/Navigation/field_navigation.c
    Control/Navigation/field_trajectory_tracker.c

    Device/Camera/Maxicampro/Camera_revice.c
    # K230 I2C QR logic is temporarily disabled. Keep the source file for
    # later re-enablement after its protocol constants are finalized.
    # Device/Camera/K230/k230_i2c_slave.c
    Device/Radar/Radar_reveice.c
    Device/IMU/Bmi088/bmi088.c
    Device/IMU/Bmi088/mahony_ahrs.c
    Device/IMU/Bmi088/imu_attitude.c
    Device/IMU/HWT101/hwt101.c
    Device/IMU/HWT101/hwt101_i2c.c
    Device/IMU/HWT101/wit_c_sdk.c
    Device/Motor/ZDT_Motor/Emm_V5.c
    Device/Motor/ZDT_Motor/Emm_Transport.c
    Device/Motor/Dm_Motor/dm_motor.c
    Device/Screen/tjc_usart_hmi.c
    Device/USB/usb_debug.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Application

    ${CMAKE_CURRENT_SOURCE_DIR}/Config

    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Actuator
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Arm
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Command
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Steer
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Localization
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Mission
    ${CMAKE_CURRENT_SOURCE_DIR}/Control/Navigation

    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Camera/Maxicampro
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Camera/K230
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Radar
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/Bmi088
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/IMU/HWT101
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/ZDT_Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Motor/Dm_Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Screen
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/USB
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    freertos_kernel
    m
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -u _printf_float
    -Wl,--wrap=printf,--wrap=puts,--wrap=putchar
)
