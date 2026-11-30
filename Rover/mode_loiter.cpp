#include "Rover.h"

namespace {
constexpr float SETTLE_ENTER_RATIO = 0.45f;
constexpr float SETTLE_EXIT_RATIO = 0.70f;
constexpr float NORMAL_ENTER_RATIO = 0.85f;
constexpr float QUIET_ENTER_RATIO = 1.60f;
constexpr float QUIET_ENTER_OFFSET_M = 0.60f;
constexpr float QUIET_EXIT_RATIO = 2.00f;
constexpr float QUIET_EXIT_OFFSET_M = 1.00f;
constexpr float BAILOUT_RADIUS_MULT = 3.50f;
constexpr float BAILOUT_RADIUS_MARGIN_M = 2.00f;

constexpr float REVERSE_ENTER_ERR_CD = 10000.0f;
constexpr float REVERSE_EXIT_ERR_CD = 8000.0f;
constexpr float PIVOT_DEADLOCK_ERR_CD = 8500.0f;

constexpr float NORMAL_SOFT_BAND_MIN_M = 1.00f;
constexpr float QUIET_SOFT_BAND_MIN_M = 1.50f;
constexpr float DEFAULT_SPEED_MIN_MS = 0.10f;
constexpr float QUIET_SPEED_RATIO = 0.35f;
constexpr float QUIET_SPEED_MAX_MS = 0.40f;

constexpr float QUIET_TURN_RATE_MIN_DEGS = 4.0f;
constexpr float QUIET_TURN_RATE_MAX_DEGS = 20.0f;
constexpr float QUIET_STEER_LIMIT_MIN = 0.12f;
constexpr float QUIET_STEER_LIMIT_MAX = 0.30f;
constexpr float QUIET_THROTTLE_LIMIT_MIN_PCT = 12.0f;
constexpr float QUIET_THROTTLE_LIMIT_MAX_PCT = 30.0f;
constexpr float QUIET_PIVOT_STEER_FLOOR = 0.22f;
constexpr float QUIET_PIVOT_TURN_RATE_FLOOR_DEGS = 12.0f;

constexpr float NORMAL_TURN_RATE_MIN_DEGS = 6.0f;
constexpr float NORMAL_TURN_RATE_MID_DEGS = 45.0f;
constexpr float NORMAL_TURN_RATE_MAX_DEGS = 90.0f;
constexpr float NORMAL_STEER_LIMIT_MIN = 0.15f;
constexpr float NORMAL_STEER_LIMIT_MID = 0.70f;
constexpr float NORMAL_STEER_LIMIT_MAX = 1.00f;
constexpr float NORMAL_THROTTLE_LIMIT_MIN_PCT = 15.0f;
constexpr float NORMAL_THROTTLE_LIMIT_MID_PCT = 75.0f;
constexpr float NORMAL_THROTTLE_LIMIT_MAX_PCT = 100.0f;
constexpr float NORMAL_PIVOT_STEER_FLOOR = 0.35f;
constexpr float NORMAL_PIVOT_TURN_RATE_FLOOR_DEGS = 20.0f;

constexpr float SETTLE_COAST_MIN_MS = 0.05f;
constexpr float SETTLE_COAST_MAX_MS = 0.10f;
constexpr float NORMAL_COAST_MIN_MS = 0.25f;
constexpr float NORMAL_COAST_MULT = 2.50f;
constexpr float SETTLE_GYRO_DAMP_RADS = 0.05f;
constexpr float SETTLE_DAMP_STEER_NORM = 0.20f;
constexpr float STEER_RELAX_TC_S = 0.50f;
constexpr float IN_CIRCLE_BRAKE_THR_PCT = 50.0f;
constexpr float AVOID_STOP_THR_PCT = 50.0f;
constexpr float AVOID_SPEED_EPS_MS = 1e-3f;
constexpr float STEERING_MAX_SCALE = 4500.0f;
}  // namespace

bool ModeLoiter::use_usv_boat_loiter() const
{
    return (g2.loit_usv_mode > 0) &&
           rover.is_boat() &&
           !g2.sailboat.sail_enabled() &&
           g2.motors.have_skid_steering() &&
           !g2.motors.have_vectored_thrust();
}

float ModeLoiter::wp_bearing() const
{
    if (use_usv_boat_loiter()) {
        return rover.current_loc.get_bearing_to(_destination) * 0.01f;
    }
    return _desired_yaw_cd * 0.01f;
}

bool ModeLoiter::_enter()
{
    // set _destination to reasonable stopping point
    if (!g2.wp_nav.get_stopping_location(_destination)) {
        return false;
    }

    // initialise desired speed to current speed
    if (!attitude_control.get_forward_speed(_desired_speed)) {
        _desired_speed = 0.0f;
    }

    // initialise heading to current heading
    _desired_yaw_cd = ahrs.yaw_sensor;

    _within_radius = false;
    _reversing = false;
    _bailout_active = false;
    _sampling_phase = SamplingPhase::None;
    _steer_capped_left = false;
    _steer_capped_right = false;
    _thr_capped_low = false;
    _thr_capped_high = false;

    return true;
}

void ModeLoiter::_exit()
{
    _sampling_phase = SamplingPhase::None;
    _bailout_active = false;
    _steer_capped_left = false;
    _steer_capped_right = false;
    _thr_capped_low = false;
    _thr_capped_high = false;
}

ModeLoiter::BoatLoiterTarget ModeLoiter::calc_boat_loiter_target(
    const BoatLoiterInput &in,
    bool prev_within_radius,
    bool prev_reversing,
    bool prev_bailout)
{
    BoatLoiterTarget out {};
    const float base_radius = MAX(in.loiter_radius_m, 0.0f);

    float enter_radius = base_radius * NORMAL_ENTER_RATIO;
    float exit_radius = base_radius;
    if (in.sampling_phase == SamplingPhase::Settle) {
        enter_radius = base_radius * SETTLE_ENTER_RATIO;
        exit_radius = base_radius * SETTLE_EXIT_RATIO;
    } else if (in.sampling_phase == SamplingPhase::Quiet) {
        enter_radius = MAX(base_radius * QUIET_ENTER_RATIO, base_radius + QUIET_ENTER_OFFSET_M);
        exit_radius = MAX(base_radius * QUIET_EXIT_RATIO, base_radius + QUIET_EXIT_OFFSET_M);
    }

    bool bailout = false;
    if (in.sampling_phase == SamplingPhase::Quiet) {
        const float bailout_enter_m = MAX(base_radius * BAILOUT_RADIUS_MULT, exit_radius + BAILOUT_RADIUS_MARGIN_M);
        if (!prev_bailout && in.distance_m > bailout_enter_m) {
            bailout = true;
        } else if (prev_bailout && in.distance_m > exit_radius) {
            bailout = true;
        }
    }

    const float active_thresh = prev_within_radius ? exit_radius : enter_radius;
    if (!bailout && in.distance_m <= active_thresh) {
        out.within_radius = true;
        out.reversing = prev_reversing;
        out.bailout_active = false;
        out.desired_yaw_cd = wrap_360_cd(in.yaw_cd);
        return out;
    }

    const float raw_yaw_err_cd = wrap_180_cd(in.bearing_cd - in.yaw_cd);
    bool reversing = prev_reversing;
    if (in.loiter_type == 2) {
        reversing = true;
    } else if (in.loiter_type == 1) {
        reversing = false;
    } else {
        // Apply +/-10 deg hysteresis around 90 deg to prevent forward/reverse chattering
        if (!reversing && fabsf(raw_yaw_err_cd) > REVERSE_ENTER_ERR_CD) {
            reversing = true;
        } else if (reversing && fabsf(raw_yaw_err_cd) < REVERSE_EXIT_ERR_CD) {
            reversing = false;
        }
    }

    out.within_radius = false;
    out.reversing = reversing;
    out.bailout_active = bailout;
    out.desired_yaw_cd = reversing ? wrap_360_cd(in.bearing_cd + 18000.0f) : wrap_360_cd(in.bearing_cd);

    const float yaw_error_cd = wrap_180_cd(out.desired_yaw_cd - in.yaw_cd);
    const bool quiet_limited = (in.sampling_phase == SamplingPhase::Quiet) && !bailout;
    const float dist_over = MAX(in.distance_m - exit_radius, 0.0f);
    const float soft_band_m = quiet_limited ? MAX(base_radius, QUIET_SOFT_BAND_MIN_M) : MAX(base_radius, NORMAL_SOFT_BAND_MIN_M);
    const float soft_ratio = constrain_float(dist_over / soft_band_m, 0.0f, 1.0f);

    const float default_speed = MAX(in.default_speed_ms, DEFAULT_SPEED_MIN_MS);
    const float speed_cap = quiet_limited ? MIN(default_speed * QUIET_SPEED_RATIO, QUIET_SPEED_MAX_MS) : default_speed;
    float speed = MIN(dist_over * MAX(in.speed_gain, 0.0f), speed_cap);

    const float align_ratio = constrain_float(cosf(radians(yaw_error_cd * 0.01f)), 0.0f, 1.0f);
    speed *= align_ratio;
    if (reversing) {
        speed = -speed;
    }
    out.desired_speed_ms = speed;

    if (quiet_limited) {
        out.turn_rate_max_degs = linear_interpolate(QUIET_TURN_RATE_MIN_DEGS, QUIET_TURN_RATE_MAX_DEGS, soft_ratio, 0.0f, 1.0f);
        out.steer_limit_norm = linear_interpolate(QUIET_STEER_LIMIT_MIN, QUIET_STEER_LIMIT_MAX, soft_ratio, 0.0f, 1.0f);
        out.throttle_limit_pct = linear_interpolate(QUIET_THROTTLE_LIMIT_MIN_PCT, QUIET_THROTTLE_LIMIT_MAX_PCT, soft_ratio, 0.0f, 1.0f);
        if (fabsf(yaw_error_cd) > PIVOT_DEADLOCK_ERR_CD) {
            out.steer_limit_norm = MAX(out.steer_limit_norm, QUIET_PIVOT_STEER_FLOOR);
            out.turn_rate_max_degs = MAX(out.turn_rate_max_degs, QUIET_PIVOT_TURN_RATE_FLOOR_DEGS);
        }
    } else {
        const float outer_ratio = constrain_float((dist_over - soft_band_m) / soft_band_m, 0.0f, 1.0f);
        if (dist_over <= soft_band_m) {
            out.turn_rate_max_degs = linear_interpolate(NORMAL_TURN_RATE_MIN_DEGS, NORMAL_TURN_RATE_MID_DEGS, soft_ratio, 0.0f, 1.0f);
            out.steer_limit_norm = linear_interpolate(NORMAL_STEER_LIMIT_MIN, NORMAL_STEER_LIMIT_MID, soft_ratio, 0.0f, 1.0f);
            out.throttle_limit_pct = linear_interpolate(NORMAL_THROTTLE_LIMIT_MIN_PCT, NORMAL_THROTTLE_LIMIT_MID_PCT, soft_ratio, 0.0f, 1.0f);
        } else {
            out.turn_rate_max_degs = linear_interpolate(NORMAL_TURN_RATE_MID_DEGS, NORMAL_TURN_RATE_MAX_DEGS, outer_ratio, 0.0f, 1.0f);
            out.steer_limit_norm = linear_interpolate(NORMAL_STEER_LIMIT_MID, NORMAL_STEER_LIMIT_MAX, outer_ratio, 0.0f, 1.0f);
            out.throttle_limit_pct = linear_interpolate(NORMAL_THROTTLE_LIMIT_MID_PCT, NORMAL_THROTTLE_LIMIT_MAX_PCT, outer_ratio, 0.0f, 1.0f);
        }
        if (fabsf(yaw_error_cd) > PIVOT_DEADLOCK_ERR_CD) {
            out.steer_limit_norm = MAX(out.steer_limit_norm, NORMAL_PIVOT_STEER_FLOOR);
            out.turn_rate_max_degs = MAX(out.turn_rate_max_degs, NORMAL_PIVOT_TURN_RATE_FLOOR_DEGS);
        }
    }
    return out;
}

void ModeLoiter::update_boat()
{
    _distance_to_destination = rover.current_loc.get_distance(_destination);

    BoatLoiterInput in {};
    in.distance_m = _distance_to_destination;
    in.bearing_cd = rover.current_loc.get_bearing_to(_destination);
    in.yaw_cd = ahrs.yaw_sensor;
    in.loiter_radius_m = g2.loit_radius;
    in.speed_gain = g2.loiter_speed_gain;
    in.default_speed_ms = g2.wp_nav.get_default_speed();
    in.loiter_type = g2.loit_type;
    in.sampling_phase = _sampling_phase;

    const BoatLoiterTarget target = calc_boat_loiter_target(in, _within_radius, _reversing, _bailout_active);
    _within_radius = target.within_radius;
    _reversing = target.reversing;
    _bailout_active = target.bailout_active;
    _desired_yaw_cd = target.desired_yaw_cd;

    float forward_speed = 0.0f;
    const bool have_speed = attitude_control.get_forward_speed(forward_speed);
    const float coast_thresh = (_sampling_phase == SamplingPhase::Settle)
        ? MIN(MAX(attitude_control.get_stop_speed(), SETTLE_COAST_MIN_MS), SETTLE_COAST_MAX_MS)
        : MAX(attitude_control.get_stop_speed() * NORMAL_COAST_MULT, NORMAL_COAST_MIN_MS);

    if (target.within_radius) {
        _steer_capped_left = false;
        _steer_capped_right = false;

        if (_sampling_phase == SamplingPhase::Settle && fabsf(ahrs.get_gyro().z) > SETTLE_GYRO_DAMP_RADS) {
            float damp_steer = attitude_control.get_steering_out_rate(
                0.0f,
                g2.motors.limit.steer_left,
                g2.motors.limit.steer_right,
                rover.G_Dt);
            damp_steer = constrain_float(damp_steer, -SETTLE_DAMP_STEER_NORM, SETTLE_DAMP_STEER_NORM);
            g2.motors.set_steering(damp_steer * STEERING_MAX_SCALE);
        } else {
            attitude_control.get_steering_rate_pid().relax_integrator(0.0f, rover.G_Dt, STEER_RELAX_TC_S);
            attitude_control.get_steering_rate_pid().reset_filter();
            g2.motors.set_steering(0.0f);
        }

        if (_sampling_phase == SamplingPhase::Quiet || !have_speed || fabsf(forward_speed) <= coast_thresh) {
            _desired_speed = 0.0f;
            _thr_capped_low = false;
            _thr_capped_high = false;
            g2.motors.set_throttle(0.0f);
        } else {
            _desired_speed = 0.0f;
            const bool motor_lim_low = g2.motors.limit.throttle_lower || attitude_control.pitch_limited() || _thr_capped_low;
            const bool motor_lim_high = g2.motors.limit.throttle_upper || attitude_control.pitch_limited() || _thr_capped_high;
            bool stopped = false;
            float throttle_out = 100.0f * attitude_control.get_throttle_out_stop(
                motor_lim_low,
                motor_lim_high,
                g.speed_cruise,
                g.throttle_cruise * 0.01f,
                rover.G_Dt,
                stopped);
            _thr_capped_low = throttle_out < -IN_CIRCLE_BRAKE_THR_PCT;
            _thr_capped_high = throttle_out > IN_CIRCLE_BRAKE_THR_PCT;
            throttle_out = constrain_float(throttle_out, -IN_CIRCLE_BRAKE_THR_PCT, IN_CIRCLE_BRAKE_THR_PCT);
            g2.motors.set_throttle(throttle_out);
        }
        return;
    }

    float steering_out = attitude_control.get_steering_out_heading(
        radians(_desired_yaw_cd * 0.01f),
        radians(target.turn_rate_max_degs),
        g2.motors.limit.steer_left || _steer_capped_left,
        g2.motors.limit.steer_right || _steer_capped_right,
        rover.G_Dt);
    _steer_capped_left = steering_out < -target.steer_limit_norm;
    _steer_capped_right = steering_out > target.steer_limit_norm;
    steering_out = constrain_float(steering_out, -target.steer_limit_norm, target.steer_limit_norm);
    if (_sampling_phase == SamplingPhase::Quiet && !target.bailout_active) {
        g2.motors.set_steering(steering_out * STEERING_MAX_SCALE);
    } else {
        set_steering(steering_out * STEERING_MAX_SCALE);
    }

    float desired_speed = target.desired_speed_ms;
    bool avoidance_limiting = false;
#if AP_AVOIDANCE_ENABLED
    const float pre_avoid_speed = desired_speed;
    g2.avoid.adjust_speed(0.0f, 0.5f * attitude_control.get_decel_max(), ahrs.get_yaw_rad(), desired_speed, rover.G_Dt);
    avoidance_limiting = (fabsf(desired_speed) < fabsf(pre_avoid_speed) - AVOID_SPEED_EPS_MS) || g2.avoid.limits_active();
#endif
    _desired_speed = desired_speed;

    const float eff_thr_lim = avoidance_limiting
        ? MAX(target.throttle_limit_pct, AVOID_STOP_THR_PCT)
        : target.throttle_limit_pct;
    const bool motor_lim_low = g2.motors.limit.throttle_lower || attitude_control.pitch_limited() || _thr_capped_low;
    const bool motor_lim_high = g2.motors.limit.throttle_upper || attitude_control.pitch_limited() || _thr_capped_high;

    if (is_zero(desired_speed)) {
        const float stop_thresh = avoidance_limiting ? attitude_control.get_stop_speed() : coast_thresh;
        if (have_speed && fabsf(forward_speed) > stop_thresh) {
            bool stopped = false;
            float throttle_out = 100.0f * attitude_control.get_throttle_out_stop(
                motor_lim_low,
                motor_lim_high,
                g.speed_cruise,
                g.throttle_cruise * 0.01f,
                rover.G_Dt,
                stopped);
            _thr_capped_low = throttle_out < -eff_thr_lim;
            _thr_capped_high = throttle_out > eff_thr_lim;
            throttle_out = constrain_float(throttle_out, -eff_thr_lim, eff_thr_lim);
            g2.motors.set_throttle(throttle_out);
        } else {
            _thr_capped_low = false;
            _thr_capped_high = false;
            g2.motors.set_throttle(0.0f);
        }
        return;
    }

    float throttle_out = 100.0f * attitude_control.get_throttle_out_speed(
        desired_speed,
        motor_lim_low,
        motor_lim_high,
        g.speed_cruise,
        g.throttle_cruise * 0.01f,
        rover.G_Dt);

    bool brake_suppressed_low = false;
    bool brake_suppressed_high = false;
    if (!avoidance_limiting) {
        if (is_positive(desired_speed) && is_negative(throttle_out) &&
            (!have_speed || forward_speed <= coast_thresh)) {
            throttle_out = 0.0f;
            brake_suppressed_low = true;
        } else if (is_negative(desired_speed) && is_positive(throttle_out) &&
                   (!have_speed || forward_speed >= -coast_thresh)) {
            throttle_out = 0.0f;
            brake_suppressed_high = true;
        }
    }

    _thr_capped_low = brake_suppressed_low || (throttle_out < -eff_thr_lim);
    _thr_capped_high = brake_suppressed_high || (throttle_out > eff_thr_lim);
    throttle_out = constrain_float(throttle_out, -eff_thr_lim, eff_thr_lim);
    g2.motors.set_throttle(throttle_out);
}

void ModeLoiter::update()
{
    if (use_usv_boat_loiter()) {
        update_boat();
        return;
    }

    // get distance (in meters) to destination
    _distance_to_destination = rover.current_loc.get_distance(_destination);

    const float loiter_radius = g2.sailboat.tack_enabled() ? g2.sailboat.get_loiter_radius() : g2.loit_radius;

    // if within loiter radius slew desired speed towards zero and use existing desired heading
    if (_distance_to_destination <= loiter_radius) {
        // sailboats should not stop unless motoring
        const float desired_speed_within_radius = g2.sailboat.tack_enabled() ? 0.1f : 0.0f;
        _desired_speed = attitude_control.get_desired_speed_accel_limited(desired_speed_within_radius, rover.G_Dt);

        // if we have a sail but not trying to use it then point into the wind
        if (!g2.sailboat.tack_enabled() && g2.sailboat.sail_enabled()) {
            _desired_yaw_cd = degrees(g2.windvane.get_true_wind_direction_rad()) * 100.0f;
        }
    } else {
        // P controller with hard-coded gain to convert distance to desired speed
        _desired_speed = MIN((_distance_to_destination - loiter_radius) * g2.loiter_speed_gain, g2.wp_nav.get_default_speed());

        // calculate bearing to destination
        _desired_yaw_cd = rover.current_loc.get_bearing_to(_destination);
        float yaw_error_cd = wrap_180_cd(_desired_yaw_cd - ahrs.yaw_sensor);
        // if destination is behind vehicle, reverse towards it
        if ((fabsf(yaw_error_cd) > 9000 && g2.loit_type == 0) || g2.loit_type == 2) {
            _desired_yaw_cd = wrap_180_cd(_desired_yaw_cd + 18000);
            yaw_error_cd = wrap_180_cd(_desired_yaw_cd - ahrs.yaw_sensor);
            _desired_speed = -_desired_speed;
        }

        // reduce desired speed if yaw_error is large
        // 45deg of error reduces speed to 75%, 90deg of error reduces speed to 50%
        float yaw_error_ratio = 1.0f - constrain_float(fabsf(yaw_error_cd / 9000.0f), 0.0f, 1.0f) * 0.5f;
        _desired_speed *= yaw_error_ratio;
    }

    // 0 turn rate is no limit
    float turn_rate = 0.0;

    // make sure sailboats don't try and sail directly into the wind
    if (g2.sailboat.use_indirect_route(_desired_yaw_cd)) {
        _desired_yaw_cd = g2.sailboat.calc_heading(_desired_yaw_cd);
        if (g2.sailboat.tacking()) {
            // use pivot turn rate for tacks
            turn_rate = g2.wp_nav.get_pivot_rate();
        }
    }

    // run steering and throttle controllers
    calc_steering_to_heading(_desired_yaw_cd, turn_rate);
    calc_throttle(_desired_speed, true);
}

// get desired location
bool ModeLoiter::get_desired_location(Location& destination) const
{
    destination = _destination;
    return true;
}
