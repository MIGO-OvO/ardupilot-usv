#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#error Only for SITL
#endif
    if (getenv("USV_LAB") && hal.util->get_soft_armed()) {
        static FILE *nav = fopen("nav.csv", "w");
        static uint32_t last_record;
        const uint32_t now = AP_HAL::millis();
        const auto &wp = g2.wp_nav;
        if (!last_record) {
            fprintf(nav, "sim_s,dist,xt,yaw,rate,speed,lat_i,command,action,waiting,recovery,resumed,enabled\n");
        }
        if (now - last_record >= 99) {
            fprintf(nav, "%.3f,%.4f,%.4f,%.3f,%.3f,%.4f,%.4f,%.3f,0,0,0,0,0\n",
                    now * 0.001, _distance_to_destination, -wp.crosstrack_error_m(), degrees(ahrs.get_yaw_rad()),
                    degrees(ahrs.get_yaw_rate_earth()), wp.get_speed(), g2.pos_control.get_vel_pid().get_i().length(),
                    degrees(wp.get_turn_rate_rads()));
            fflush(nav);
            last_record = now;
        }
    }
