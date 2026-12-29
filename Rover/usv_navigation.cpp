#include "Rover.h"

#if AP_ROVER_USV_NAV_ENABLED

// The stock navigator owns the route, speed limits and avoidance. Only replace
// its final rate/speed demands on an ordinary forward AUTO survey leg.
bool ModeAuto::update_usv_navigation(float nudge_speed_max)
{
    const auto &wp = g2.wp_nav;
    bool enabled = g2.usv_nav_mode == 1 && rover.control_mode == this &&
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
    if (!enabled || trigger_off) {
        // A transient avoidance or pilot override must not grant another attempt on this leg.
        if (usv_nav.last_ms != 0) {
            const bool attempted = usv_nav.attempted;
            usv_nav = {};
            usv_nav.attempted = attempted;
        }
        if (trigger_off) {
            stop_vehicle();
            return true;
        }
        return false;
    }
    float speed = wp.get_speed();
    float turn_rate = wp.get_turn_rate_rads();
    const USVStop reason = usv_adjust_navigation(speed, turn_rate);
    if (reason != USVStop::None) {
        usv_hold(reason);
        return true;
    }

    // The AUTO trigger was checked above, and position control already applied avoidance.
    Mode::calc_throttle(speed, false);
    usv_set_steering(turn_rate);
    return true;
}

ModeAuto::USVStop ModeAuto::usv_adjust_navigation(float &speed, float &turn_rate)
{
    auto &s = usv_nav;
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
    if (s.last_ms != 0 && ((reset_ms != s.reset_ms && fabsf(reset_angle) > radians(30)) ||
                           fabsf(wrap_PI(yaw - s.yaw - rate * dt)) > radians(30))) {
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
    const bool bad_field = !isfinite(strength) || strength < 185 || strength > 875 ||
                           fabsf(wrap_PI(direction - s.field_dir)) > radians(50);
    s.bad_field_s = bad_field ? s.bad_field_s + dt : 0;
    if ((bad_field && (s.last_ms == 0 || s.recovering)) || s.bad_field_s > 0.4f) {
        return USVStop::Compass;
    }
    s.yaw = yaw;
    s.reset_ms = reset_ms;
    s.last_ms = now;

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
    float accuracy = 0;
    const bool reliable = max_speed >= 0.2f && AP::gps().status() >= AP_GPS_FixType::FIX_3D &&
                          AP::gps().speed_accuracy(accuracy) && ground > MAX(0.16f, 3 * accuracy);
    if (reliable && !bad_field && !s.recovering && fabsf(rate) < radians(12) &&
        fabsf(xt) < 2 && fabsf(g2.motors.get_steering()) < 3600) {
        const float slip = constrain_float(wrap_PI(atan2f(vel.y, vel.x) - yaw), -1.1f, 1.1f);
        s.slip += constrain_float((slip - s.slip) * 0.65f, -0.19f, 0.19f) * dt;
    } else if (!reliable) {
        s.slip *= expf(-dt / 5);
    }
    // At low speed use cross-track position instead of noisy GPS course.
    if (!s.recovering && !bad_field && fabsf(xt) < 1.5f && fabsf(rate) < radians(10) &&
        ground > 0.04f && !g2.motors.limit.steer_left && !g2.motors.limit.steer_right) {
        s.trim += dt * constrain_float(0.11f * xt - 0.01f * s.trim, -0.04f, 0.04f);
        s.trim = constrain_float(s.trim, -0.75f, 0.75f);
    }
    const float lookahead = MAX(0.8f, max_speed * 3);
    const float los = wrap_PI(course - atan2f(xt, lookahead) - s.slip - s.trim);
    const float error = wrap_PI(los - yaw);
    s.net += rate * dt;
    s.swept += fabsf(rate) * dt;
    if (!s.recovering && usv_spin_detected(now, max_speed)) {
        if (s.attempted || bad_field || peak >= 0.95f) {
            return USVStop::Spin;
        }
        s.attempted = s.recovering = true;
        attitude_control.get_steering_rate_pid().reset_I();
        g2.pos_control.get_vel_pid().reset_I();
        s.budget = fabsf(error) + radians(35);
        s.elapsed_s = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "USV: spin, correcting heading");
    }
    if (s.recovering) {
        s.elapsed_s += dt;
        s.budget -= fabsf(rate) * dt;
        if (s.budget < 0 || s.elapsed_s > 9) {
            return USVStop::Spin;
        }
        if (fabsf(error) < radians(8) && fabsf(rate) < radians(10)) {
            s.recovering = false;
            s.count = 0;
        }
    }

    const float slow = constrain_float((0.22f - max_speed) / 0.12f, 0, 1);
    const float settled = constrain_float(fabsf(s.trim) / radians(15), 0, 1);
    const float target = s.recovering ? 1 : constrain_float((fabsf(error) - radians(20)) / radians(45),
                                                           0.28f * slow * settled, 1);
    s.weight += constrain_float(target - s.weight, -dt * 0.4f, dt * 2);
    const float desired = attitude_control.get_turn_rate_from_heading(yaw + 0.28f * error, radians(35));
    turn_rate = (1 - s.weight) * turn_rate + s.weight * desired;
    turn_rate = turn_rate * (1 - 0.18f * slow * settled) - 0.16f * slow * settled * rate;
    if (s.recovering || s.weight > 0.2f || (fabsf(speed) < 0.025f && _distance_to_destination > 3)) {
        auto &pid = g2.pos_control.get_vel_pid();
        pid.set_integrator(pid.get_i() * expf(-dt / 0.85f));
    }
    if (s.recovering) {
        turn_rate = desired;
        speed = 0;
    }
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
    if (g2.wp_nav.get_speed_max() >= 0.2f && throttle > 0.04f && fabsf(ahrs.get_yaw_rate_earth()) < radians(4) &&
        fabsf(turn_rate) < radians(5) && !s.recovering && is_zero(s.bad_field_s) && !limit.steer_left && !limit.steer_right) {
        const float before = s.bias;
        s.bias = constrain_float(before + constrain_float(pid.get_i() / throttle, -0.5f, 0.5f) * rover.G_Dt / 8, -0.32f, 0.32f);
        pid.set_integrator(pid.get_i() - (s.bias - before) * throttle);
    }
    const float output = attitude_control.get_steering_out_rate(turn_rate, limit.steer_left, limit.steer_right, rover.G_Dt);
    set_steering(constrain_float(output + s.bias * MAX(0.0f, throttle), -1, 1) * 4500);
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
    case USVStop::Navigation:
    case USVStop::None:
        break;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "USV: HOLD - %s", message);
    attitude_control.get_steering_rate_pid().reset_I();
    g2.pos_control.get_vel_pid().reset_I();
    g2.motors.set_throttle(0);
    g2.motors.set_steering(0);
    const bool motion_fault = reason == USVStop::Spin || reason == USVStop::Blocked;
    if (!rover.set_mode(rover.mode_hold, motion_fault ? ModeReason::CRASH_FAILSAFE : ModeReason::EKF_FAILSAFE)) {
        start_stop();
    }
}

#endif // AP_ROVER_USV_NAV_ENABLED
