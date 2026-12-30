#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#error Only for SITL
#endif
    // Observe the flight code without supplying it a control input or fault identifier.
    const auto record_nav = [&](float speed_cmd, float rate_cmd, USVStop action) {
        if (!getenv("USV_LAB") || !hal.util->get_soft_armed()) {
            return;
        }
        static FILE *nav = fopen("nav.csv", "w");
        static uint32_t last_record;
        const uint32_t now = AP_HAL::millis();
        if (!last_record) {
            fprintf(nav, "sim_s,dist,xt,yaw,mag,rate,requested,speed,lat_i,beta,weight,bias,recovery,action,command,trim,enabled,waiting,resumed,trust,verify,wp,limit,sm,dy,ff\n");
        }
        if (now - last_record >= 99 || action != USVStop::None) {
            fprintf(nav, "%.3f,%.4f,%.4f,%.3f,%.2f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.5f,%u,%u,%.3f,%.3f,%u,%u,%u,%u,%u,%u,%.3f,%.4f,%.3f,%.6f\n",
                    now * 0.001, _distance_to_destination, -wp.crosstrack_error_m(), degrees(ahrs.get_yaw_rad()),
                    AP::compass().get_field().length(), degrees(ahrs.get_yaw_rate_earth()),
                    degrees(wp.get_turn_rate_rads()), speed_cmd, g2.pos_control.get_vel_pid().get_i().length(),
                    degrees(usv_nav.slip), usv_nav.weight, usv_nav.bias, unsigned(usv_nav.recovering),
                    unsigned(action), degrees(rate_cmd), degrees(usv_nav.trim), unsigned(enabled),
                    unsigned(usv_nav.waiting), unsigned(usv_nav.resumed), unsigned(usv_nav.trust),
                    unsigned(usv_nav.verifying), unsigned(mission.get_current_nav_index()), wp.get_speed_max(),
                    usv_nav.innovation, degrees(usv_nav.residual), usv_nav.ff);
            fflush(nav);
            last_record = now;
        }
    };
    if (!enabled) {
        record_nav(wp.get_speed(), wp.get_turn_rate_rads(), USVStop::None);
    }
