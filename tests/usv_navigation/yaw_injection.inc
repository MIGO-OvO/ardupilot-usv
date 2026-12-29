// Independent fault experiment. Both controllers see the same single EKF yaw discontinuity.
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#error Only for SITL
#endif
if (getenv("USV_RESET_DUE") && yawAlignComplete) {
    static uint32_t injected_lanes;
    const uint32_t lane = 1U << imu_index;
    if (!(injected_lanes & lane)) {
        injected_lanes |= lane;
        const ftype yaw = stateStruct.quat.get_euler_yaw();
        resetQuatStateYawOnly(wrap_PI(yaw - radians(167.0f)), sq(frontend->_yawNoise.get()),
                              rotationOrder::TAIT_BRYAN_321);
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "LAB: injected yaw reset IMU%u", unsigned(imu_index));
    }
}
