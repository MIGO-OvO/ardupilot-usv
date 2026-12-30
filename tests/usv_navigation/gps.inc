#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#error Only for SITL
#endif
    if (getenv("USV_SCATTER") && hal.util->get_soft_armed()) {
        // Correlated sub-metre horizontal errors in degrees, at the simulated latitude.
        const float seconds = now_ms * 0.001f;
        const float phase = atof(getenv("USV_PHASE"));
        d.latitude += (0.45f * sinf(0.61f * seconds + phase) + 0.21f * sinf(1.87f * seconds)) / 111319.5f;
        d.longitude += (0.50f * cosf(0.47f * seconds + phase) + 0.20f * sinf(1.63f * seconds)) / 90780.0f;
    }
