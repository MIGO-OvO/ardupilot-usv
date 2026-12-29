// SITL only, one fresh process per single straight leg. No access to model state.
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#error Only for SITL
#endif
if (getenv("USV_LAB") && mode_number() == Number::AUTO && hal.util->get_soft_armed()) {
    static const bool enabled = strcmp(getenv("USV_CONTROL"), "los") == 0;
    static FILE *nav = fopen("nav.csv", "w");
    static uint32_t last_record, reset_stamp;
    static float prev_yaw, bad_field_time, ref_dir, beta, weight, bias;
    static float blocked, trim, net, swept;
    static uint32_t sample_ms;
    struct Sample {
        float net, swept, distance, bearing;
    };
    static Sample history[361];
    static unsigned count;
    static bool recovery, attempted;
    static float budget, elapsed;
    const float dt = rover.G_Dt;
    const uint32_t now = AP_HAL::millis();
    const float yaw = ahrs.get_yaw_rad();
    const float rate = ahrs.get_yaw_rate_earth();
    const Vector3f field_body = AP::compass().get_field();
    const Vector3f field_ne = ahrs.get_rotation_body_to_ned() * field_body;
    const float field = field_body.length();
    const float dir = atan2f(field_ne.y, field_ne.x);
    const float xt = -g2.wp_nav.crosstrack_error_m();
    const float bearing = radians(0.01f * g2.wp_nav.wp_bearing_cd());
    const float max_speed = g2.wp_nav.get_speed_max();
    float reset_angle = 0;
    const uint32_t stamp = ahrs.getLastYawResetAngle(reset_angle);
    if (!last_record) {
        fprintf(nav, "sim_s,dist,xt,yaw,mag,rate,requested,speed,lat_i,beta,weight,bias,recovery,action,command,trim\n");
        ref_dir = dir;
        reset_stamp = stamp;
        prev_yaw = yaw;
    }
    const bool reset = (stamp != reset_stamp && fabsf(reset_angle) > radians(30)) ||
                       fabsf(wrap_PI(yaw - prev_yaw - rate*dt)) > radians(30);
    prev_yaw = yaw;
    reset_stamp = stamp;
    const bool bad_field = !AP::compass().healthy() || field > 875 || field < 185 ||
                           fabsf(wrap_PI(dir - ref_dir)) > radians(50);
    bad_field_time = bad_field ? bad_field_time + dt : 0;
    int action = reset ? 1 : (bad_field_time > 0.4f ? 2 : 0);
    float demand = g2.wp_nav.get_turn_rate_rads();
    float speed = g2.wp_nav.get_speed();
    const bool assist = enabled && rover.is_boat() && g2.motors.have_skid_steering() &&
                        !g2.wp_nav.get_reversed() && g2.wp_nav.is_destination_valid() &&
                        max_speed <= 0.6f && !g2.wp_nav.reached_destination();
    Vector3f vel;
    if (assist && !action && !ahrs.get_velocity_NED(vel)) {
        action = 5;
    }
    if (assist && !action) {
        const float peak = fabsf(g2.motors.get_steering())/4500 + fabsf(g2.motors.get_throttle())/100;
        const bool stalled = peak > 0.9f && fabsf(rate) < radians(5) && fabsf(demand) > radians(12) &&
                             vel.xy().length() < 0.15f && _distance_to_destination > 5;
        blocked = stalled ? blocked + dt : MAX(0.0f, blocked - 2*dt);
        if (blocked >= 5) {
            action = 4;
        }
        const float course = g2.wp_nav.get_oa_origin().get_bearing(g2.wp_nav.get_oa_destination());
        const float ground = vel.xy().length();
        float accuracy = 0;
        const bool reliable = max_speed >= 0.2f && AP::gps().speed_accuracy(accuracy) && ground > MAX(0.16f, 3*accuracy);
        if (reliable && !bad_field && !recovery && fabsf(rate) < radians(12) && fabsf(xt) < 2 && fabsf(g2.motors.get_steering()) < 3600) {
            const float slip = constrain_float(wrap_PI(atan2f(vel.y, vel.x) - yaw), -1.1f, 1.1f);
            beta += constrain_float((slip - beta)*0.65f, -0.19f, 0.19f)*dt;
        } else if (!reliable) {
            beta *= expf(-dt/5);
        }
        // Slow integral line-of-sight correction from position, without using noisy GPS course.
        if (!recovery && !bad_field && fabsf(xt) < 1.5f && fabsf(rate) < radians(10) &&
            ground > 0.04f && !g2.motors.limit.steer_left && !g2.motors.limit.steer_right) {
            trim += dt * constrain_float(0.11f*xt - 0.01f*trim, -0.04f, 0.04f);
            trim = constrain_float(trim, -0.75f, 0.75f);
        }
        const float lookahead = MAX(0.8f, max_speed*3);
        const float los = wrap_PI(course - atan2f(xt, lookahead) - beta - trim);
        const float error = wrap_PI(los - yaw);
        net += rate*dt;
        swept += fabsf(rate)*dt;
        if (now - sample_ms >= 99 && !recovery) {
            sample_ms = now;
            history[count % ARRAY_SIZE(history)] = {net, swept, _distance_to_destination, bearing};
            for (const unsigned window : {120U, 360U}) {
                if (count < window) {
                    continue;
                }
                const Sample &start = history[(count-window) % ARRAY_SIZE(history)];
                const float angle = fabsf(net - start.net);
                if (angle < radians(300) || angle < 0.85f*(swept-start.swept) ||
                    start.distance-_distance_to_destination >= MAX(1.0f, 0.04f*window*max_speed)) {
                    continue;
                }
                float lo = 0, hi = 0, nearest = start.distance;
                for (unsigned j = count-window+1; j <= count; ++j) {
                    const Sample &p = history[j % ARRAY_SIZE(history)];
                    const float delta = wrap_PI(p.bearing - start.bearing);
                    lo = MIN(lo, delta);
                    hi = MAX(hi, delta);
                    nearest = MIN(nearest, p.distance);
                }
                if (hi-lo >= radians(30) || nearest <= 5) {
                    continue;
                }
                if (attempted || bad_field || peak >= 0.95f) {
                    action = 3;
                } else {
                    attempted = recovery = true;
                    // The rate loop was integrating against an unresponsive actuator.
                    attitude_control.get_steering_rate_pid().reset_I();
                    g2.pos_control.get_vel_pid().reset_I();
                    budget = fabsf(error) + radians(35);
                    elapsed = 0;
                }
                break;
            }
            ++count;
        }
        if (recovery) {
            elapsed += dt;
            budget -= fabsf(rate)*dt;
            if (budget < 0 || elapsed > 9) {
                action = 3;
            } else if (fabsf(error) < radians(8) && fabsf(rate) < radians(10)) {
                recovery = false;
                count = 0;
            }
        }
        const float low_speed = constrain_float((0.22f - max_speed)/0.12f, 0, 1);
        const float settled = constrain_float(fabsf(trim)/radians(15), 0, 1);
        const float target = recovery ? 1 : constrain_float((fabsf(error)-radians(20))/radians(45),
                                                             0.28f*low_speed*settled, 1);
        weight += constrain_float(target-weight, -dt*0.4f, dt*2);
        const float desired = attitude_control.get_turn_rate_from_heading(yaw + 0.28f*error, radians(35));
        demand = (1-weight)*demand + weight*desired;
        demand = demand*(1 - 0.18f*low_speed*settled) - 0.16f*low_speed*settled*rate;
        if (recovery || weight > 0.2f || (fabsf(speed) < 0.025f && _distance_to_destination > 3)) {
            auto &pid = g2.pos_control.get_vel_pid();
            pid.set_integrator(pid.get_i() * expf(-dt/0.85f));
        }
        if (recovery) {
            demand = desired;
            speed = 0;
        }
    }
    if (now - last_record >= 99 || (enabled && action)) {
        fprintf(nav, "%.3f,%.4f,%.4f,%.3f,%.2f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.5f,%u,%d,%.3f,%.3f\n",
                now*0.001, _distance_to_destination, xt, degrees(yaw), field, degrees(rate),
                degrees(g2.wp_nav.get_turn_rate_rads()), speed, g2.pos_control.get_vel_pid().get_i().length(),
                degrees(beta), weight, bias, unsigned(recovery), action, degrees(demand), degrees(trim));
        fflush(nav);
        last_record = now;
    }
    if (enabled && action) {
        g2.pos_control.get_vel_pid().reset_I();
        g2.motors.set_throttle(0);
        g2.motors.set_steering(0);
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "LAB: stop reason %d", action);
        rover.set_mode(rover.mode_hold, (action == 3 || action == 4) ? ModeReason::CRASH_FAILSAFE : ModeReason::EKF_FAILSAFE);
        return;
    }
    if (assist) {
#if AP_AVOIDANCE_ENABLED
        if (g2.avoid.limits_active()) {
            calc_throttle(g2.wp_nav.get_speed(), false);
            calc_steering_from_turn_rate(fabsf(attitude_control.get_desired_speed()) <= attitude_control.get_stop_speed() ?
                                         0.0f : g2.wp_nav.get_turn_rate_rads());
            return;
        }
#endif
        calc_throttle(speed, false);
        // Transfer a small, bounded steady rate-loop trim into the forward differential command.
        auto &steer = attitude_control.get_steering_rate_pid();
        const float throttle = g2.motors.get_throttle() * 0.01f;
        const bool learning = max_speed >= 0.2f && throttle > 0.04f && fabsf(rate) < radians(4) && fabsf(demand) < radians(5) &&
                              !recovery && !bad_field && !g2.motors.limit.steer_left && !g2.motors.limit.steer_right;
        if (learning) {
            const float before = bias;
            bias = constrain_float(bias + constrain_float(steer.get_i()/throttle, -0.5f, 0.5f)*dt/8, -0.32f, 0.32f);
            steer.set_integrator(steer.get_i() - (bias-before)*throttle);
        }
        const float output = attitude_control.get_steering_out_rate(demand, g2.motors.limit.steer_left,
                                                                    g2.motors.limit.steer_right, dt);
        set_steering(constrain_float(output + bias*MAX(0.0f, throttle), -1, 1)*4500);
        return;
    }
}
