#include "Rover.h"

#if AP_ROVER_USV_NAV_ENABLED

// The stock navigator owns the route, speed limits and avoidance. Only replace
// its final rate/speed demands on an ordinary forward AUTO survey leg.
bool ModeAuto::update_usv_navigation(float nudge_speed_max)
{
    const auto &wp = g2.wp_nav;
    auto &s = usv_nav;
    const int8_t mode = g2.usv_nav_mode;
    bool enabled = (mode >= 1 && mode <= 3) && rover.control_mode == this &&
                   hal.util->get_soft_armed() && rover.is_boat() && g2.motors.have_skid_steering() &&
                   !g2.sailboat.sail_enabled() && _submode == SubMode::WP &&
                   mission.get_current_nav_id() == MAV_CMD_NAV_WAYPOINT &&
                   wp.is_destination_valid() && !wp.reached_destination() && !wp.get_reversed() &&
                   nudge_speed_max <= 0.6f && wp.tracking_original_leg() &&
                   !(wp.is_fast_waypoint() && _distance_to_destination <= MAX(5.0f, wp.get_radius()));
#if AP_AVOIDANCE_ENABLED
    enabled = enabled && !g2.avoid.limits_active();
#endif
    const bool trigger_off = enabled && !check_trigger();
    const bool changed = s.last_ms && (mode != s.mode || (s.mode == 3 && s.options != g2.usv_nav_options));
    if ((s.waiting != USVStop::None || s.recovering || s.verifying) &&
        (!enabled || trigger_off || changed || rover.failsafe.bits)) {
        usv_hold(USVStop::Navigation);
        return true;
    }
    if (!enabled || trigger_off || changed) {
        // A transient avoidance or pilot override must not grant another attempt on this leg.
        if (usv_nav.last_ms != 0) {
            if (s.mode == 3 || changed) {
                attitude_control.relax_I();
                g2.pos_control.get_vel_pid().reset_I();
            }
            const bool attempted = usv_nav.attempted;
            usv_nav = {};
            usv_nav.attempted = attempted;
        }
        if (trigger_off) {
            stop_vehicle();
            return true;
        }
        if (!enabled) {
            return false;
        }
    }
    s.mode = mode;
    s.options = g2.usv_nav_options;
    float speed = wp.get_speed();
    float turn_rate = wp.get_turn_rate_rads();
    const USVStop reason = usv_adjust_navigation(speed, turn_rate);
    if (reason != USVStop::None) {
        usv_hold(reason);
        return true;
    }
    if (usv_nav.waiting != USVStop::None) {
        attitude_control.relax_I();
        g2.pos_control.get_vel_pid().reset_I();
        g2.motors.set_throttle(0);
        g2.motors.set_steering(0);
        usv_log(s.waiting, 0, 0);
        return true;
    }

    // The AUTO trigger was checked above, and position control already applied avoidance.
    if (s.recovering) {
        g2.motors.set_throttle(0);
    } else {
        Mode::calc_throttle(speed, false);
    }
    usv_set_steering(turn_rate);
    usv_log(USVStop::None, speed, turn_rate);
    return true;
}

void ModeAuto::usv_pause(USVStop reason, const Location &loc)
{
    auto &s = usv_nav;
    s.waiting = reason;
    s.attempted = true;
    s.mission_ms = mission.last_change_time_ms();
    s.waypoint = mission.get_current_nav_index();
    s.pause_loc = loc;
    s.pause_yaw = s.yaw;
    s.elapsed_s = 0;
    s.quiet_s = 0;
    s.budget = radians(180);
    s.trust = USVTrust::Verifying;
    s.ff = 0;
    s.log_ms = 0;
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "USV: %s, AUTO paused", reason == USVStop::Spin ? "spin" : "compass");
}

ModeAuto::USVStop ModeAuto::usv_check_pause(const Location &loc, float direction_error, float strength, float rate)
{
    auto &s = usv_nav;
    const float dt = rover.G_Dt;
    s.elapsed_s += dt;
    s.budget -= fabsf(rate) * dt;
    s.pause_yaw = wrap_PI(s.pause_yaw + rate * dt);
    // A plausible field alone is insufficient if the EKF has realigned while stopped.
    if (rover.failsafe.bits || AP::gps().status() < AP_GPS_FixType::FIX_3D ||
        AP_HAL::millis() - AP::gps().last_message_time_ms() > 1000 ||
        s.pause_loc.get_distance(loc) > 3 || fabsf(wrap_PI(s.yaw - s.pause_yaw)) > radians(15)) {
        return USVStop::Navigation;
    }
    if (s.elapsed_s >= 8 || s.budget <= 0) {
        return s.waiting;
    }
    // With the props neutral, wind can still rotate a healthy hull. Require a
    // tighter stop for a suspected propulsion fault than for magnetic recovery.
    const float quiet_rate = s.waiting == USVStop::Spin ? radians(5) : radians(10);
    const bool quiet = strength >= 200 && strength <= 850 && direction_error < radians(20) &&
                       (s.mode != 3 || (s.innovation < 0.8f && s.hacc <= 2.5f && fabsf(s.residual) < radians(5))) &&
                       fabsf(rate) < quiet_rate && AP_HAL::millis() - AP::compass().last_update_ms() < 250;
    s.quiet_s = quiet ? s.quiet_s + dt : 0;
    if (s.quiet_s >= 2) {
        s.recovering = s.waiting == USVStop::Spin;
        s.waiting = USVStop::None;
        s.resumed = true;
        s.verifying = s.mode == 3;
        s.trust = USVTrust::Normal;
        s.progress = {};
        s.log_ms = 0;
        s.count = 0;
        s.elapsed_s = 0;
        s.filtered_rate = s.cross_speed = s.bias = s.slip = s.trim = s.weight = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "USV: stable, resuming AUTO");
    }
    return USVStop::None;
}

ModeAuto::USVStop ModeAuto::usv_check_integrity(float step, bool reset, float reset_angle, bool &bad_field)
{
    auto &s = usv_nav;
    const float dt = rover.G_Dt;
    const uint32_t now = AP_HAL::millis();
    const auto &compass = AP::compass();
    const auto &gps = AP::gps();
    nav_filter_status status;
    float vv, pv, hv, tv;
    Vector3f mv;
    if (gps.status() < AP_GPS_FixType::FIX_3D || now - gps.last_message_time_ms() > 1000 ||
        !ahrs.get_filter_status(status) || !status.flags.attitude || status.flags.gps_glitching ||
        !ahrs.get_variances(vv, pv, hv, mv, tv) || mv.is_nan() || mv.is_inf()) {
        return USVStop::Navigation;
    }
    if (!ahrs.use_compass() || !compass.healthy() || now - compass.last_update_ms() > 250) {
        return USVStop::Compass;
    }
    if (!gps.horizontal_accuracy(s.hacc) || !isfinite(s.hacc) || s.hacc <= 0) {
        s.hacc = 3;
    }
    s.innovation = MAX(mv.x, MAX(mv.y, mv.z));
    s.residual = s.residual * expf(-dt / 1.5f) + step;
    if (fabsf(s.residual) > radians(20) || (reset && fabsf(reset_angle) > radians(15))) {
        return USVStop::YawReset;
    }
    if (reset) {
        attitude_control.relax_I();
        g2.pos_control.get_vel_pid().reset_I();
        s.slip = s.trim = s.bias = 0;
        s.progress = {};
        if (s.recovering || s.verifying || s.waiting != USVStop::None) {
            return USVStop::YawReset;
        }
    }
    bad_field |= s.innovation >= 1 || fabsf(s.residual) > radians(10);
    if (s.waiting == USVStop::None) {
        const bool suspect = reset || bad_field || s.innovation >= 0.8f ||
                             fabsf(s.residual) > radians(5) || s.hacc > 2.5f;
        s.good_s = suspect ? 0 : s.good_s + dt;
        if (suspect) {
            s.trust = USVTrust::Degraded;
        } else if (s.good_s >= 2) {
            s.trust = USVTrust::Normal;
        }
        if ((s.recovering || s.verifying) && suspect) {
            return USVStop::Navigation;
        }
    }
    return USVStop::None;
}

ModeAuto::USVStop ModeAuto::usv_adjust_navigation(float &speed, float &turn_rate)
{
    auto &s = usv_nav;
    const bool survey = s.mode == 3;
    const bool adaptive = s.mode >= 2;
    const bool damping = s.mode == 2 || (survey && (s.options & Damping));
    const bool guidance = !survey || (s.options & Guidance);
    Vector3f vel;
    Location loc;
    if (rover.failsafe.ekf || !rover.ekf_position_ok() || !ahrs.get_location(loc) || !ahrs.get_velocity_NED(vel)) {
        return USVStop::Navigation;
    }

    const float dt = rover.G_Dt;
    const uint32_t now = AP_HAL::millis();
    if (dt > 0.25f || (s.last_ms != 0 && now - s.last_ms > 250)) {
        // Never continue an interrupted recovery or integrate across a scheduler gap.
        return s.recovering ? USVStop::Spin : USVStop::Navigation;
    }
    const float yaw = ahrs.get_yaw_rad();
    const float rate = ahrs.get_yaw_rate_earth();
    if (!isfinite(yaw) || !isfinite(rate) || !isfinite(vel.x) || !isfinite(vel.y)) {
        return USVStop::Navigation;
    }
    float reset_angle = 0;
    const uint32_t reset_ms = ahrs.getLastYawResetAngle(reset_angle);
    const float step = s.last_ms ? wrap_PI(yaw - s.yaw - rate * dt) : 0;
    const bool reset = s.last_ms && reset_ms != s.reset_ms;
    if ((reset && fabsf(reset_angle) > radians(30)) || fabsf(step) > radians(30)) {
        s.residual = step;
        return USVStop::YawReset;
    }

    const auto &compass = AP::compass();
    if (!compass.available() || compass.get_count() == 0 || !compass.use_for_yaw()) {
        return USVStop::Compass;
    }
    const Vector3f field = compass.get_field();
    const Vector3f field_ne = ahrs.get_rotation_body_to_ned() * field;
    const float direction = atan2f(field_ne.y, field_ne.x);
    if (s.last_ms == 0) {
        s.field_dir = direction;
    }
    const float strength = field.length();
    const float direction_error = fabsf(wrap_PI(direction - s.field_dir));
    if (!isfinite(strength) || !isfinite(direction_error)) {
        return USVStop::Compass;
    }
    bool bad_field = strength < 185 || strength > 875 || direction_error > radians(50);
    if (survey) {
        const USVStop integrity = usv_check_integrity(step, reset, reset_angle, bad_field);
        if (integrity != USVStop::None) {
            return integrity;
        }
    }
    const bool restart = !survey || ((s.options & Restart) && s.forward_s >= 2 && now - s.last_forward_ms < 18000 &&
                                     s.hacc <= 2.5f && s.progress.high_demand < 2 &&
                                     _distance_to_destination > MAX(5.0f, g2.wp_nav.get_radius()));
    s.bad_field_s = bad_field ? s.bad_field_s + dt : 0;
    if (bad_field && (s.last_ms == 0 || s.recovering || s.waiting == USVStop::Spin)) {
        return USVStop::Compass;
    }
    s.yaw = yaw;
    s.reset_ms = reset_ms;
    s.last_ms = now;
    if (s.waiting != USVStop::None) {
        speed = turn_rate = 0;
        const USVStop result = usv_check_pause(loc, direction_error, strength, rate);
        if (result != USVStop::None || s.waiting != USVStop::None) {
            return result;
        }
    } else if (s.bad_field_s > 0.4f) {
        if (!adaptive || !restart || s.attempted || rover.failsafe.bits) {
            return USVStop::Compass;
        }
        usv_pause(USVStop::Compass, loc);
        speed = turn_rate = 0;
        return USVStop::None;
    }

    const float ground = vel.xy().length();
    const float peak = fabsf(g2.motors.get_steering()) / 4500 + fabsf(g2.motors.get_throttle()) / 100;
    const bool stalled = peak > 0.9f && fabsf(rate) < radians(5) && fabsf(turn_rate) > radians(12) &&
                         ground < 0.15f && _distance_to_destination > 5;
    s.blocked_s = stalled ? s.blocked_s + dt : MAX(0.0f, s.blocked_s - 2 * dt);
    if (s.blocked_s >= 5) {
        return USVStop::Blocked;
    }

    const auto &wp = g2.wp_nav;
    const float max_speed = wp.get_speed_max();
    // AR_WPNav returns vehicle % track. LOS uses positive error to starboard.
    const float xt = -wp.crosstrack_error_m();
    const float course = wp.get_oa_origin().get_bearing(wp.get_oa_destination());
    const bool trusted = s.trust == USVTrust::Normal && !bad_field;
    const auto &limits = g2.motors.limit;
    const bool saturated = limits.steer_left || limits.steer_right || limits.throttle_lower || limits.throttle_upper;
    const float along = vel.x * cosf(course) + vel.y * sinf(course);
    if (survey && !s.recovering) {
        if (s.verifying) {
            if (is_zero(s.verify_s)) {
                s.verify_distance = _distance_to_destination;
            }
            s.verify_s += dt;
            if (s.verify_distance - _distance_to_destination > MAX(0.5f, s.hacc) &&
                along > 0.3f * max_speed && fabsf(rate) < radians(12)) {
                s.verifying = false;
                GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "USV: route progress verified");
            } else if (s.verify_s > 10 + s.hacc / MAX(0.1f, max_speed)) {
                return USVStop::NoProgress;
            }
        }
        if (trusted && !saturated && along > 0.4f * max_speed && fabsf(rate) < radians(12)) {
            s.forward_s = MIN(3.0f, s.forward_s + dt);
            s.last_forward_ms = now;
        }
        const USVStop motion = usv_check_progress(course, xt, ground, peak, max_speed);
        if (motion != USVStop::None) {
            return motion;
        }
    }
    float accuracy = 0;
    const bool reliable = max_speed >= 0.2f && AP::gps().status() >= AP_GPS_FixType::FIX_3D &&
                          AP::gps().speed_accuracy(accuracy) && isfinite(accuracy) && accuracy >= 0 &&
                          ground > MAX(0.16f, 3 * accuracy);
    if (guidance && reliable && trusted && !s.recovering && fabsf(rate) < radians(12) &&
        (!survey || (!saturated && along > 0.04f)) &&
        fabsf(xt) < 2 && fabsf(g2.motors.get_steering()) < 3600) {
        const float slip = constrain_float(wrap_PI(atan2f(vel.y, vel.x) - yaw), -1.1f, 1.1f);
        s.slip += constrain_float((slip - s.slip) * 0.65f, -0.19f, 0.19f) * dt;
    } else if (!reliable || survey) {
        s.slip *= expf(-dt / 5);
    }
    // At low speed use cross-track position instead of noisy GPS course.
    if (guidance && trusted && !s.recovering && fabsf(xt) < 1.5f && fabsf(rate) < radians(10) &&
        (!survey || (!saturated && along > 0.025f && !reliable)) &&
        ground > 0.04f && !g2.motors.limit.steer_left && !g2.motors.limit.steer_right) {
        // Unwind a stale crab angle quickly when the cross-track error reverses.
        if (adaptive && xt * s.trim < 0 && fabsf(xt) > 0.1f) {
            s.trim *= expf(-0.44f * dt);
        }
        s.trim += dt * constrain_float(0.11f * xt - 0.01f * s.trim, -0.04f, 0.04f);
        s.trim = constrain_float(s.trim, -0.75f, 0.75f);
    } else if (survey) {
        s.trim *= expf(-dt / 5);
    }
    const float nominal = survey ? constrain_float(g2.usv_nav_look, 0.5f, 3.0f) : 0.8f;
    const float capture = constrain_float((fabsf(xt) - 0.08f) / 0.2f, 0, 1);
    const float lookahead = MAX(nominal * (survey ? 1 - 0.5f * capture : 1), MAX(max_speed * 3, MIN(3.0f, s.hacc)));
    const float los = wrap_PI(course - atan2f(xt, lookahead) - s.slip - s.trim);
    const float error = wrap_PI(los - yaw);
    s.net += rate * dt;
    s.swept += fabsf(rate) * dt;
    if (!s.recovering && usv_spin_detected(now, max_speed)) {
        if (s.attempted || !trusted || !restart || peak >= 0.95f || (survey && saturated)) {
            return USVStop::Spin;
        }
        if (adaptive) {
            if (rover.failsafe.bits) {
                return USVStop::Spin;
            }
            usv_pause(USVStop::Spin, loc);
            speed = turn_rate = 0;
            return USVStop::None;
        }
        s.attempted = s.recovering = true;
        s.mission_ms = mission.last_change_time_ms();
        s.waypoint = mission.get_current_nav_index();
        attitude_control.get_steering_rate_pid().reset_I();
        g2.pos_control.get_vel_pid().reset_I();
        s.elapsed_s = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "USV: spin, correcting heading");
    }
    if (s.recovering) {
        if (is_zero(s.elapsed_s)) {
            s.budget = fabsf(error) + radians(35);
        }
        s.elapsed_s += dt;
        s.budget -= fabsf(rate) * dt;
        if (s.budget < 0 || s.elapsed_s > 9) {
            return USVStop::Spin;
        }
        if (fabsf(error) < radians(8) && fabsf(rate) < radians(10)) {
            s.recovering = false;
            s.count = 0;
            s.elapsed_s = 0;
        }
    }

    const float slow = constrain_float((0.22f - max_speed) / 0.12f, 0, 1);
    const float settled = constrain_float(fabsf(s.trim) / radians(15), 0, 1);
    const float target = s.recovering ? 1 : constrain_float((fabsf(error) - radians(20)) / radians(45),
                                                           0.28f * slow * settled, 1);
    s.weight += constrain_float((guidance ? target : 0) - s.weight, -dt * 0.4f, dt * 2);
    const float desired = attitude_control.get_turn_rate_from_heading(yaw + 0.28f * error, radians(35));
    if (survey && guidance && s.hacc > 0.5f && !s.recovering) {
        const float noise = constrain_float((s.hacc - 0.5f) / 1.0f, 0, 1);
        const float heading = attitude_control.get_turn_rate_from_heading(yaw + 0.12f * error, radians(18));
        turn_rate += 0.7f * noise * (heading - turn_rate);
    }
    turn_rate = (1 - s.weight) * turn_rate + s.weight * desired;
    turn_rate = turn_rate * (1 - 0.18f * slow * settled) - 0.16f * slow * settled * rate;
    if (damping && !s.recovering && trusted) {
        // Damping uses measured yaw rate and lateral velocity, never a differenced GPS bearing.
        s.filtered_rate += dt / (0.25f + dt) * (rate - s.filtered_rate);
        const float lateral = vel.y * cosf(course) - vel.x * sinf(course);
        s.cross_speed += dt / (0.35f + 0.3f * slow + dt) * (lateral - s.cross_speed);
        const float blend = constrain_float((radians(60) - fabsf(error)) / radians(25), 0, 1) *
                            constrain_float((radians(25) - fabsf(rate)) / radians(10), 0, 1);
        const float cross_gain = survey ? 0.38f : 0.20f;
        const float correction = constrain_float((1.8f - 0.95f * slow) * s.cross_speed + cross_gain * (1 - slow) * xt,
                                                 -radians(10), radians(10));
        const float rate_gain = survey ? 0.94f - 0.39f * slow : 0.78f - 0.23f * slow;
        turn_rate -= blend * (rate_gain * s.filtered_rate + correction);
    }
    if (survey && !s.recovering) {
        const float heading_error = fabsf(error);
        const bool drifting = fabsf(wrap_PI(yaw - course)) > radians(70) && fabsf(speed) < 0.025f &&
                              ground > 0.08f && fabsf(rate) < radians(5) && _distance_to_destination > 5;
        s.authority_s = drifting ? s.authority_s + dt : MAX(0.0f, s.authority_s - dt);
        if (s.authority_s > 8) {
            return USVStop::Propulsion;
        }
        if (guidance && _distance_to_destination > MAX(3.0f, wp.get_radius())) {
            const float scale = constrain_float((radians(90) - heading_error) / radians(45), 0, 1);
            speed = MIN(speed, max_speed * scale);
        }
        if (!trusted) {
            speed = constrain_float(speed, 0, 0.1f);
            turn_rate = constrain_float(turn_rate, -radians(12), radians(12));
        }
        if (!trusted || saturated || (fabsf(speed) < 0.025f && _distance_to_destination > 3)) {
            auto &steer = attitude_control.get_steering_rate_pid();
            if (!trusted || steer.get_i() * turn_rate < 0) {
                steer.set_integrator(steer.get_i() * expf(-dt / 0.5f));
            }
        }
    }
    if (adaptive && s.resumed && !s.recovering && s.elapsed_s < 5) {
        s.elapsed_s += dt;
        speed = constrain_float(speed, 0, 0.12f * s.elapsed_s);
    }
    if (s.recovering || s.weight > 0.2f || (adaptive && max_speed < 0.2f) || (survey && (!trusted || saturated)) ||
        (fabsf(speed) < 0.025f && _distance_to_destination > 3)) {
        auto &pid = g2.pos_control.get_vel_pid();
        pid.set_integrator(pid.get_i() * expf(-dt / 0.85f));
    }
    if (s.recovering) {
        turn_rate = desired;
        speed = 0;
    }
    return USVStop::None;
}

ModeAuto::USVStop ModeAuto::usv_check_progress(float course, float xt, float ground, float peak, float speed)
{
    auto &s = usv_nav;
    auto &p = s.progress;
    const float dt = rover.G_Dt;
    const float distance = _distance_to_destination;
    if (distance <= MAX(5.0f, g2.wp_nav.get_radius())) {
        p = {};
        return USVStop::None;
    }
    const float bearing = radians(g2.wp_nav.wp_bearing_cd() * 0.01f);
    const float remaining = distance * cosf(bearing - course);
    if (is_zero(p.elapsed)) {
        p.distance = distance;
        p.along = remaining;
        p.cross = fabsf(xt);
    }
    p.elapsed += dt;
    p.expected += speed * dt;
    p.path += ground * dt;
    p.uncertainty = MAX(p.uncertainty, s.hacc);
    p.high_demand += peak > 0.85f ? dt : 0;
    p.differential += g2.motors.get_steering() * dt / 4500;
    // Wait for enough commanded travel to distinguish motion from GNSS scatter.
    if (p.elapsed < 15 || (p.expected < MAX(3.0f, 4 * p.uncertainty) && p.elapsed < 90)) {
        return USVStop::None;
    }
    const float advance = p.along - remaining;
    const float closure = p.distance - distance;
    s.efficiency = advance / MAX(0.1f, p.path);
    const float margin = MAX(1.0f, 2 * p.uncertainty);
    if (fabsf(xt) > MAX(3.0f, margin) && fabsf(xt) - p.cross > margin) {
        return USVStop::OffTrack;
    }
    if (MAX(advance, closure) < 0.15f * p.expected && p.cross - fabsf(xt) < margin) {
        if (fabsf(p.differential) > 0.35f * p.elapsed) {
            return USVStop::Imbalance;
        }
        if (p.high_demand > 0.5f * p.elapsed) {
            return USVStop::Propulsion;
        }
        return USVStop::NoProgress;
    }
    p = {};
    return USVStop::None;
}

bool ModeAuto::usv_spin_detected(uint32_t now, float max_speed)
{
    auto &s = usv_nav;
    if (now - s.sample_ms < 199) {
        return false;
    }
    s.sample_ms = now;
    const uint32_t i = s.count++;
    const float bearing = radians(0.01f * g2.wp_nav.wp_bearing_cd());
    usv_history[i % ARRAY_SIZE(usv_history)] = {s.net, s.swept, _distance_to_destination, bearing};

    // Require a nearly complete, predominantly one-way turn, little progress,
    // stable waypoint bearing and a destination outside the arrival area.
    for (const unsigned window : {60U, 180U}) {
        if (i < window) {
            continue;
        }
        const auto &start = usv_history[(i - window) % ARRAY_SIZE(usv_history)];
        const float angle = fabsf(s.net - start.net);
        if (angle < radians(300) || angle < 0.85f * (s.swept - start.swept) ||
            start.distance - _distance_to_destination >= MAX(1.0f, 0.08f * window * max_speed)) {
            continue;
        }
        float lo = 0;
        float hi = 0;
        float nearest = start.distance;
        for (unsigned j = 0; j < window; j++) {
            const auto &p = usv_history[(i - j) % ARRAY_SIZE(usv_history)];
            const float delta = wrap_PI(p.bearing - start.bearing);
            lo = MIN(lo, delta);
            hi = MAX(hi, delta);
            nearest = MIN(nearest, p.distance);
        }
        if (hi - lo < radians(30) && nearest > MAX(5.0f, g2.wp_nav.get_radius())) {
            return true;
        }
    }
    return false;
}

void ModeAuto::usv_set_steering(float turn_rate)
{
    auto &s = usv_nav;
    auto &pid = attitude_control.get_steering_rate_pid();
    const float throttle = g2.motors.get_throttle() * 0.01f;
    const auto &limit = g2.motors.limit;
    // Transfer part of the existing steady bias without adding a second rate integrator.
    const bool survey = s.mode == 3;
    const bool calibrated = survey && (s.options & Calibrated);
    const bool learn = !survey || (!calibrated && (s.options & Learn) && s.good_s > 5 && !s.verifying &&
                                   s.hacc <= 1.0f && fabsf(s.trim) < radians(5) &&
                                   s.forward_s >= 2 && AP_HAL::millis() - s.last_forward_ms < 500 &&
                                   !limit.throttle_upper && !limit.throttle_lower && fabsf(s.cross_speed) < 0.04f &&
                                   fabsf(g2.wp_nav.crosstrack_error_m()) < 0.3f && fabsf(s.slip) < radians(5));
    if (learn && g2.wp_nav.get_speed_max() >= 0.2f && throttle > 0.04f && fabsf(ahrs.get_yaw_rate_earth()) < radians(4) &&
        fabsf(turn_rate) < radians(5) && !s.recovering && is_zero(s.bad_field_s) && !limit.steer_left && !limit.steer_right) {
        const float before = s.bias;
        s.bias = constrain_float(before + constrain_float(pid.get_i() / throttle, -0.5f, 0.5f) * rover.G_Dt / 8, -0.32f, 0.32f);
        pid.set_integrator(pid.get_i() - (s.bias - before) * throttle);
    }
    const float output = attitude_control.get_steering_out_rate(turn_rate, limit.steer_left, limit.steer_right, rover.G_Dt);
    s.ff = s.trust == USVTrust::Normal ? s.bias * MAX(0.0f, throttle) : 0;
    if (calibrated && throttle > 0 && !s.recovering && s.trust == USVTrust::Normal) {
        const float trim = linear_interpolate(g2.usv_ff_low, g2.usv_ff_high, throttle, 0.05f, 0.25f);
        // Use only remaining differential headroom. The stock mixer still owns saturation.
        const float room = MAX(0.0f, MIN(throttle, 1 - throttle) - fabsf(output));
        s.ff = constrain_float(trim, -0.3f, 0.3f) * throttle;
        s.ff = constrain_float(s.ff, -room, room);
    }
    set_steering(constrain_float(output + s.ff, -1, 1) * 4500);
}

void ModeAuto::usv_log(USVStop reason, float speed, float turn_rate)
{
#if HAL_LOGGING_ENABLED
    auto &s = usv_nav;
    const uint32_t now = AP_HAL::millis();
    if (s.log_ms && now - s.log_ms < 100) {
        return;
    }
    s.log_ms = now;
    const uint8_t phase = s.waiting != USVStop::None ? 1 : s.recovering ? 2 : s.verifying ? 3 : 0;
    const Vector2f i = ahrs.earth_to_body2D(g2.pos_control.get_vel_pid().get_i());
    AP::logger().WriteStreaming("USVN", "TimeUS,WP,M,Q,Why,Ph,XT,V,R,VI,RI,FF,SM,DY,Eff,W",
                               "QHBBBBffffffffff", AP_HAL::micros64(), mission.get_current_nav_index(),
                               unsigned(s.mode), unsigned(s.trust), unsigned(reason), phase,
                               -g2.wp_nav.crosstrack_error_m(), speed, degrees(turn_rate), i.y,
                               attitude_control.get_steering_rate_pid().get_i(), s.ff, s.innovation,
                               degrees(s.residual), s.efficiency, s.weight);
#endif
}

void ModeAuto::usv_hold(USVStop reason)
{
    const char *message = "navigation lost";
    switch (reason) {
    case USVStop::YawReset:
        message = "yaw reset";
        break;
    case USVStop::Compass:
        message = "compass fault";
        break;
    case USVStop::Spin:
        message = "spin recovery failed";
        break;
    case USVStop::Blocked:
        message = "no steering response";
        break;
    case USVStop::NoProgress:
        message = "no route progress";
        break;
    case USVStop::OffTrack:
        message = "cross track growing";
        break;
    case USVStop::Propulsion:
        message = "insufficient control";
        break;
    case USVStop::Imbalance:
        message = "sustained differential";
        break;
    case USVStop::Navigation:
    case USVStop::None:
        break;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "USV: HOLD - %s", message);
    const bool motion_fault = reason != USVStop::Navigation && reason != USVStop::Compass && reason != USVStop::YawReset;
    if (!motion_fault) {
        usv_nav.trust = USVTrust::Failed;
    }
    usv_nav.log_ms = 0;
    usv_log(reason, 0, 0);
    attitude_control.relax_I();
    g2.pos_control.get_vel_pid().reset_I();
    g2.motors.set_throttle(0);
    g2.motors.set_steering(0);
    if (!rover.set_mode(rover.mode_hold, motion_fault ? ModeReason::CRASH_FAILSAFE : ModeReason::EKF_FAILSAFE)) {
        start_stop();
    }
}

#endif // AP_ROVER_USV_NAV_ENABLED
