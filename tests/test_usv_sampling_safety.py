"""AP_FLAKE8_CLEAN: host checks for the native sampling entry points."""

import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def function_body(source, signature):
    start = source.index('{', source.index(signature))
    depth = 1
    pos = start + 1
    while depth:
        depth += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    return source[start:pos]


@unittest.skipUnless(shutil.which('g++'), 'requires host g++ (run in WSL/Linux)')
class SamplingSafetyTests(unittest.TestCase):
    def compile_and_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            executable = pathlib.Path(directory) / 'sampling-test'
            subprocess.run(['g++', '-x', 'c++', '-std=c++11', '-Wall', '-Werror',
                            '-o', str(executable), '-'], input=source, text=True, check=True)
            subprocess.run([str(executable)], check=True)

    def test_native_sampling_and_lua_keep_separate_lifecycles(self):
        source = (ROOT / 'Rover/mode_auto.cpp').read_text()
        harness = r'''
#include <cassert>
#include <cstdint>

uint32_t now_ms = 1;
namespace AP_HAL { uint32_t millis() { return now_ms; } }
using AP_HAL::millis;
struct {
    struct { bool can_enter = true; bool enter() { return can_enter; } } mode_guided;
} rover;
namespace AP_Mission {
struct Mission_Command { struct { struct {
    uint8_t command = 1, timeout_s = 5;
    struct { float get() const { return 0; } } arg1, arg2;
    int16_t arg3 = 0, arg4 = 0;
} nav_script_time; } content; };
}
struct ModeAuto {
    enum class SubMode { Sampling, NavScriptTime };
    SubMode _submode = SubMode::Sampling;
    struct { bool done = false; uint16_t id = 0; uint32_t start_ms = 0;
        uint8_t command = 0, timeout_s = 0; float arg1 = 0, arg2 = 0;
        int16_t arg3 = 0, arg4 = 0; } nav_scripting;
    unsigned native_starts = 0;
    bool native_done = false;
    void start_usv_sampling() { native_starts++; }
    bool verify_usv_sampling() { return native_done; }
    void do_nav_script_time(const AP_Mission::Mission_Command& cmd);
    bool verify_nav_script_time();
};
'''
        for signature in ('void ModeAuto::do_nav_script_time(const AP_Mission::Mission_Command& cmd)',
                          'bool ModeAuto::verify_nav_script_time()'):
            harness += signature + function_body(source, signature) + '\n'
        harness += r'''
int main() {
    ModeAuto mode;
    AP_Mission::Mission_Command cmd;
    mode.do_nav_script_time(cmd);
    assert(mode.native_starts == 1);
    now_ms += 6000;
    assert(!mode.verify_nav_script_time());
    mode.native_done = true;
    assert(mode.verify_nav_script_time());

    cmd.content.nav_script_time.command = 2;
    mode.do_nav_script_time(cmd);
    assert(mode._submode == ModeAuto::SubMode::NavScriptTime);
    assert(!mode.verify_nav_script_time());
    now_ms += 6000;
    assert(mode.verify_nav_script_time());
    rover.mode_guided.can_enter = false;
    mode.do_nav_script_time(cmd);
    assert(mode.verify_nav_script_time());
    assert(mode.native_starts == 1);
}
'''
        self.compile_and_run(harness)

    def test_chibios_rng_fallback_writes_exactly_the_requested_bytes(self):
        source = (ROOT / 'libraries/AP_HAL_ChibiOS/Util.cpp').read_text()
        body = function_body(source, 'bool Util::get_random_vals(')
        harness = r'''
#include <cassert>
#include <cstdint>
#include <cstring>

#define HAL_USE_HW_RNG 1
#define RNG 1
size_t available;
size_t stm32_rand_generate_nonblocking(uint8_t* data, size_t) {
    memset(data, 0xAA, available);
    return available;
}
uint16_t get_random16() { return 0xAAAA; }
struct Util { bool get_random_vals(uint8_t* data, size_t size); };
bool Util::get_random_vals(uint8_t* data, size_t size) BODY

int main() {
    Util util;
    for (size_t size = 0; size <= 8; size++) {
        for (available = 0; available <= size; available++) {
            uint8_t data[10] {};
            assert(util.get_random_vals(data + 1, size));
            assert(data[0] == 0 && data[size + 1] == 0);
            for (size_t i = 1; i <= size; i++) {
                assert(data[i] == 0xAA);
            }
        }
    }
}
'''
        self.compile_and_run(harness.replace('BODY', body))

    def test_boat_loiter_target_smooth_and_hysteresis(self):
        loiter_src = (ROOT / 'Rover/mode_loiter.cpp').read_text()
        consts = 'namespace ' + function_body(loiter_src, 'namespace {')
        body = function_body(loiter_src, 'ModeLoiter::BoatLoiterTarget ModeLoiter::calc_boat_loiter_target(')
        harness = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>

template <typename T>
static inline T MAX(T a, T b) { return a > b ? a : b; }
template <typename T>
static inline T MIN(T a, T b) { return a < b ? a : b; }
static inline float constrain_float(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline float linear_interpolate(float low_output, float high_output, float var_value, float var_low, float var_high) {
    if (var_value <= var_low) { return low_output; }
    if (var_value >= var_high) { return high_output; }
    return low_output + (high_output - low_output) * ((var_value - var_low) / (var_high - var_low));
}
static inline float radians(float deg) { return deg * 0.017453292519943295f; }
static inline float wrap_180_cd(float angle) {
    while (angle > 18000.0f) { angle -= 36000.0f; }
    while (angle <= -18000.0f) { angle += 36000.0f; }
    return angle;
}
static inline float wrap_360_cd(float angle) {
    float res = std::fmod(angle, 36000.0f);
    if (res < 0.0f) { res += 36000.0f; }
    return res;
}

CONSTS

struct ModeLoiter {
    enum class SamplingPhase : uint8_t { None = 0, Settle = 1, Quiet = 2 };
    struct BoatLoiterInput {
        float distance_m;
        float bearing_cd;
        float yaw_cd;
        float loiter_radius_m;
        float speed_gain;
        float default_speed_ms;
        int8_t loiter_type;
        SamplingPhase sampling_phase;
    };
    struct BoatLoiterTarget {
        bool within_radius;
        bool reversing;
        bool bailout_active;
        float desired_yaw_cd;
        float desired_speed_ms;
        float turn_rate_max_degs;
        float steer_limit_norm;
        float throttle_limit_pct;
    };
    static BoatLoiterTarget calc_boat_loiter_target(
        const BoatLoiterInput &in,
        bool prev_within_radius,
        bool prev_reversing,
        bool prev_bailout);
};

ModeLoiter::BoatLoiterTarget ModeLoiter::calc_boat_loiter_target(
    const BoatLoiterInput &in,
    bool prev_within_radius,
    bool prev_reversing,
    bool prev_bailout) BODY

int main() {
    using Phase = ModeLoiter::SamplingPhase;
    ModeLoiter::BoatLoiterInput base{1.5f, 9000.0f, 1200.0f, 2.0f, 0.5f, 1.5f, 0, Phase::None};

    // Inside circle with prev_within=false -> enters when <= 0.85 * 2.0 = 1.7m, preserves prev_reversing
    auto in_circle = ModeLoiter::calc_boat_loiter_target(base, false, true, false);
    assert(in_circle.within_radius);
    assert(in_circle.reversing);
    assert(!in_circle.bailout_active);
    assert(std::fabs(in_circle.desired_yaw_cd - 1200.0f) < 1e-3f);
    assert(std::fabs(in_circle.desired_speed_ms) < 1e-6f);

    // Spatial hysteresis: at 1.85m, stays outside if prev_within=false, stays inside if prev_within=true
    auto band = base;
    band.distance_m = 1.85f;
    assert(!ModeLoiter::calc_boat_loiter_target(band, false, false, false).within_radius);
    assert(ModeLoiter::calc_boat_loiter_target(band, true, false, false).within_radius);

    // Progressive two-stage ramp outside circle up to full 100% authority far away
    auto edge = base;
    edge.distance_m = 2.02f;
    edge.bearing_cd = 6000.0f;
    edge.yaw_cd = 0.0f;
    auto t_edge = ModeLoiter::calc_boat_loiter_target(edge, false, false, false);
    auto mid = edge;
    mid.distance_m = 3.0f;
    auto t_mid = ModeLoiter::calc_boat_loiter_target(mid, false, false, false);
    auto far = edge;
    far.distance_m = 6.5f;
    auto t_far = ModeLoiter::calc_boat_loiter_target(far, false, false, false);
    assert(t_edge.turn_rate_max_degs < t_mid.turn_rate_max_degs && t_mid.turn_rate_max_degs < t_far.turn_rate_max_degs);
    assert(t_edge.steer_limit_norm < t_mid.steer_limit_norm && t_mid.steer_limit_norm < t_far.steer_limit_norm);
    assert(t_edge.throttle_limit_pct < t_mid.throttle_limit_pct && t_mid.throttle_limit_pct < t_far.throttle_limit_pct);
    assert(std::fabs(t_far.throttle_limit_pct - 100.0f) < 1e-3f);

    // Forward/reverse hysteresis (10000 cd enter / 8000 cd exit) and [0, 36000) desired_yaw_cd
    auto hys = edge;
    hys.distance_m = 3.0f;
    hys.yaw_cd = 0.0f;
    hys.bearing_cd = 9500.0f;
    auto t_fwd_95 = ModeLoiter::calc_boat_loiter_target(hys, false, false, false);
    assert(!t_fwd_95.reversing);
    assert(t_fwd_95.steer_limit_norm >= 0.35f - 1e-4f);
    hys.bearing_cd = 10100.0f;
    auto t_rev = ModeLoiter::calc_boat_loiter_target(hys, false, false, false);
    assert(t_rev.reversing);
    assert(t_rev.desired_yaw_cd >= 0.0f && t_rev.desired_yaw_cd < 36000.0f);
    hys.bearing_cd = 8200.0f;
    assert(ModeLoiter::calc_boat_loiter_target(hys, false, true, false).reversing);
    hys.bearing_cd = 7900.0f;
    assert(!ModeLoiter::calc_boat_loiter_target(hys, false, true, false).reversing);

    // Reversing toward east (bearing=5000 cd -> desired_yaw=23000 cd, never negative)
    hys.bearing_cd = 5000.0f;
    hys.yaw_cd = 23000.0f;
    auto t_east = ModeLoiter::calc_boat_loiter_target(hys, false, false, false);
    assert(t_east.reversing);
    assert(std::fabs(t_east.desired_yaw_cd - 23000.0f) < 1e-3f);

    // Settle phase pulls inside 0.70 * 2.0 = 1.4m (still active at 1.6m < LOIT_RADIUS)
    auto settle = base;
    settle.sampling_phase = Phase::Settle;
    settle.distance_m = 1.6f;
    assert(!ModeLoiter::calc_boat_loiter_target(settle, true, false, false).within_radius);
    settle.distance_m = 0.8f;
    assert(ModeLoiter::calc_boat_loiter_target(settle, false, false, false).within_radius);

    // Quiet phase expands silent zone to 4.0m and enforces bailout >= 7.0m with hysteresis down to 4.0m
    auto quiet = base;
    quiet.sampling_phase = Phase::Quiet;
    quiet.distance_m = 3.8f;
    auto t_q_in = ModeLoiter::calc_boat_loiter_target(quiet, true, false, false);
    assert(t_q_in.within_radius && !t_q_in.bailout_active);

    quiet.distance_m = 5.5f;
    quiet.bearing_cd = 0.0f;
    quiet.yaw_cd = 0.0f;
    auto t_q_out = ModeLoiter::calc_boat_loiter_target(quiet, false, false, false);
    assert(!t_q_out.within_radius && !t_q_out.bailout_active);
    assert(t_q_out.turn_rate_max_degs <= 20.0f + 1e-4f);
    assert(t_q_out.steer_limit_norm <= 0.30f + 1e-4f);
    assert(t_q_out.throttle_limit_pct <= 30.0f + 1e-4f);
    assert(std::fabs(t_q_out.desired_speed_ms) <= 0.40f + 1e-4f);

    quiet.distance_m = 7.2f;
    auto t_bail = ModeLoiter::calc_boat_loiter_target(quiet, false, false, false);
    assert(t_bail.bailout_active);
    assert(t_bail.throttle_limit_pct > 50.0f);

    quiet.distance_m = 5.0f;
    assert(ModeLoiter::calc_boat_loiter_target(quiet, false, false, true).bailout_active);
    quiet.distance_m = 3.9f;
    auto t_bail_done = ModeLoiter::calc_boat_loiter_target(quiet, false, false, true);
    assert(!t_bail_done.bailout_active && !t_bail_done.within_radius);
    quiet.distance_m = 3.1f;
    auto t_reentered = ModeLoiter::calc_boat_loiter_target(quiet, false, false, false);
    assert(!t_reentered.bailout_active && t_reentered.within_radius);
}
'''
        self.compile_and_run(harness.replace('CONSTS', consts).replace('BODY', body))

    def test_update_boat_closed_loop_anti_reverse_and_avoidance(self):
        loiter_src = (ROOT / 'Rover/mode_loiter.cpp').read_text()
        consts = 'namespace ' + function_body(loiter_src, 'namespace {')
        calc_body = function_body(loiter_src, 'ModeLoiter::BoatLoiterTarget ModeLoiter::calc_boat_loiter_target(')
        update_body = function_body(loiter_src, 'void ModeLoiter::update_boat()')
        harness = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>

#define AP_AVOIDANCE_ENABLED 1

template <typename T>
static inline T MAX(T a, T b) { return a > b ? a : b; }
template <typename T>
static inline T MIN(T a, T b) { return a < b ? a : b; }
static inline float constrain_float(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline float linear_interpolate(float low_output, float high_output, float var_value, float var_low, float var_high) {
    if (var_value <= var_low) { return low_output; }
    if (var_value >= var_high) { return high_output; }
    return low_output + (high_output - low_output) * ((var_value - var_low) / (var_high - var_low));
}
static inline bool is_zero(float v) { return std::fabs(v) < 1e-6f; }
static inline bool is_positive(float v) { return v > 1e-6f; }
static inline bool is_negative(float v) { return v < -1e-6f; }
static inline float radians(float deg) { return deg * 0.017453292519943295f; }
static inline float wrap_180_cd(float angle) {
    while (angle > 18000.0f) { angle -= 36000.0f; }
    while (angle <= -18000.0f) { angle += 36000.0f; }
    return angle;
}
static inline float wrap_360_cd(float angle) {
    float res = std::fmod(angle, 36000.0f);
    if (res < 0.0f) { res += 36000.0f; }
    return res;
}

uint32_t g_now_ms = 1000;
namespace AP_HAL { uint32_t millis() { return g_now_ms; } }

struct Vector3f { float x, y, z; };
struct Location {
    float sim_dist_m = 0.0f;
    float sim_bearing_cd = 0.0f;
    float get_distance(const Location &) const { return sim_dist_m; }
    float get_bearing_to(const Location &) const { return sim_bearing_cd; }
};
struct {
    float yaw_sensor = 0.0f;
    Vector3f gyro{0.0f, 0.0f, 0.0f};
    float get_yaw_rad() const { return radians(yaw_sensor * 0.01f); }
    const Vector3f &get_gyro() const { return gyro; }
} ahrs;

struct {
    float speed_cruise = 2.0f;
    float throttle_cruise = 50.0f;
} g;

struct {
    float loit_radius = 2.0f;
    float loiter_speed_gain = 0.5f;
    int8_t loit_type = 0;
    struct { float get_default_speed() const { return 1.5f; } } wp_nav;
    struct {
        bool steer_left = false;
        bool steer_right = false;
        bool throttle_lower = false;
        bool throttle_upper = false;
    } motors_limit;
    struct Motors {
        struct {
            bool steer_left = false;
            bool steer_right = false;
            bool throttle_lower = false;
            bool throttle_upper = false;
        } limit;
        float throttle = 0.0f;
        float steering = 0.0f;
        void set_throttle(float t) { throttle = t; }
        void set_steering(float s) { steering = s; }
    } motors;
    struct {
        bool force_zero = false;
        bool active = false;
        void adjust_speed(float, float, float, float &speed, float) {
            if (force_zero) { speed = 0.0f; }
        }
        bool limits_active() const { return active; }
    } avoid;
} g2;

struct {
    Location current_loc;
    float G_Dt = 0.02f;
} rover;

struct MockPID {
    bool relaxed = false;
    bool filtered_reset = false;
    void relax_integrator(float, float, float) { relaxed = true; }
    void reset_filter() { filtered_reset = true; }
};

struct MockAttitudeControl {
    float sim_forward_speed = 0.0f;
    bool sim_have_speed = true;
    float _stop_speed = 0.1f;
    float _accel_max = 1.0f;
    float _desired_speed = 0.0f;
    uint32_t _speed_last_ms = 0;
    float _integrator = 0.0f;
    bool last_stop_lim_low = false;
    bool last_stop_lim_high = false;
    unsigned stop_calls = 0;
    unsigned rate_steer_calls = 0;
    MockPID steer_pid;

    MockPID &get_steering_rate_pid() { return steer_pid; }
    bool get_forward_speed(float &s) const { s = sim_forward_speed; return sim_have_speed; }
    float get_stop_speed() const { return _stop_speed; }
    float get_decel_max() const { return _accel_max; }
    bool pitch_limited() const { return false; }
    bool speed_control_active() const {
        return _speed_last_ms != 0 && (g_now_ms - _speed_last_ms) <= 200;
    }
    float get_desired_speed_accel_limited(float desired, float dt) const {
        if (!speed_control_active()) { return desired; }
        float step = _accel_max * dt;
        return constrain_float(desired, _desired_speed - step, _desired_speed + step);
    }
    float get_steering_out_rate(float target_rate, bool, bool, float) {
        rate_steer_calls++;
        return constrain_float(target_rate - ahrs.gyro.z, -1.0f, 1.0f);
    }
    float get_steering_out_heading(float heading_rad, float rate_max, bool, bool, float) {
        float err = std::atan2(std::sin(heading_rad - ahrs.get_yaw_rad()),
                               std::cos(heading_rad - ahrs.get_yaw_rad()));
        float rate = constrain_float(err * 2.0f, -rate_max, rate_max);
        return constrain_float(rate * 0.4f, -1.0f, 1.0f);
    }
    float get_throttle_out_speed(float desired, bool lim_low, bool lim_high,
                                 float cruise_spd, float cruise_thr, float dt) {
        if (!speed_control_active()) { _desired_speed = sim_forward_speed; }
        _speed_last_ms = g_now_ms;
        _desired_speed = get_desired_speed_accel_limited(desired, dt);
        float err = _desired_speed - sim_forward_speed;
        if (!(lim_low && err < 0.0f) && !(lim_high && err > 0.0f)) {
            _integrator = constrain_float(_integrator + err * 0.2f * dt, -1.0f, 1.0f);
        }
        return _desired_speed * (cruise_thr / cruise_spd) + err * 0.2f + _integrator;
    }
    float get_throttle_out_stop(bool lim_low, bool lim_high,
                                float cruise_spd, float cruise_thr, float dt, bool &stopped) {
        stop_calls++;
        last_stop_lim_low = lim_low;
        last_stop_lim_high = lim_high;
        stopped = false;
        return get_throttle_out_speed(0.0f, lim_low, lim_high, cruise_spd, cruise_thr, dt);
    }
};

CONSTS

struct ModeLoiter {
    enum class SamplingPhase : uint8_t { None = 0, Settle = 1, Quiet = 2 };
    struct BoatLoiterInput {
        float distance_m;
        float bearing_cd;
        float yaw_cd;
        float loiter_radius_m;
        float speed_gain;
        float default_speed_ms;
        int8_t loiter_type;
        SamplingPhase sampling_phase;
    };
    struct BoatLoiterTarget {
        bool within_radius;
        bool reversing;
        bool bailout_active;
        float desired_yaw_cd;
        float desired_speed_ms;
        float turn_rate_max_degs;
        float steer_limit_norm;
        float throttle_limit_pct;
    };

    MockAttitudeControl attitude_control;
    Location _destination;
    float _distance_to_destination = 0.0f;
    float _desired_speed = 0.0f;
    float _desired_yaw_cd = 0.0f;
    bool _within_radius = false;
    bool _reversing = false;
    bool _bailout_active = false;
    SamplingPhase _sampling_phase = SamplingPhase::None;
    bool _steer_capped_left = false;
    bool _steer_capped_right = false;
    bool _thr_capped_low = false;
    bool _thr_capped_high = false;
    unsigned stick_mixing_calls = 0;

    void set_steering(float v) {
        stick_mixing_calls++;
        g2.motors.set_steering(v);
    }
    static BoatLoiterTarget calc_boat_loiter_target(
        const BoatLoiterInput &in,
        bool prev_within_radius,
        bool prev_reversing,
        bool prev_bailout);
    void update_boat();
};

ModeLoiter::BoatLoiterTarget ModeLoiter::calc_boat_loiter_target(
    const BoatLoiterInput &in,
    bool prev_within_radius,
    bool prev_reversing,
    bool prev_bailout) CALC_BODY

void ModeLoiter::update_boat() UPDATE_BODY

int main() {
    // 1. P0-1 Case A: Backward drift after >200ms coasting must NEVER command reverse throttle
    {
        ModeLoiter loit;
        loit._within_radius = true;
        loit.attitude_control.sim_forward_speed = 0.0f;
        rover.current_loc.sim_dist_m = 1.0f;
        loit.update_boat();
        g_now_ms += 300; // exceed 200ms timeout
        rover.current_loc.sim_dist_m = 2.4f;
        rover.current_loc.sim_bearing_cd = 0.0f;
        ahrs.yaw_sensor = 0.0f;
        loit.attitude_control.sim_forward_speed = -0.24f;
        for (int i = 0; i < 30; ++i) {
            g_now_ms += 20;
            loit.update_boat();
            assert(g2.motors.throttle >= 0.0f);
        }
    }

    // 2. P0-1 Case B: Forward overshoot requiring reverse must NEVER accelerate forward
    {
        ModeLoiter loit;
        loit._within_radius = true;
        rover.current_loc.sim_dist_m = 1.0f;
        loit.update_boat();
        g_now_ms += 300;
        rover.current_loc.sim_dist_m = 2.6f;
        rover.current_loc.sim_bearing_cd = 18000.0f;
        ahrs.yaw_sensor = 0.0f;
        g2.loit_type = 2;
        loit.attitude_control.sim_forward_speed = 0.45f;
        for (int i = 0; i < 30; ++i) {
            g_now_ms += 20;
            loit.update_boat();
            assert(g2.motors.throttle <= 0.0f);
        }
        g2.loit_type = 0;
    }

    // 3. P0-2: Settle phase brakes speeds > 0.10 m/s inside circle and damps yaw gyro
    {
        ModeLoiter loit;
        loit._sampling_phase = ModeLoiter::SamplingPhase::Settle;
        loit._within_radius = false;
        rover.current_loc.sim_dist_m = 0.8f;
        ahrs.gyro.z = 0.12f;
        loit.attitude_control.sim_forward_speed = 0.20f;
        for (int i = 0; i < 15; ++i) {
            g_now_ms += 20;
            loit.update_boat();
        }
        assert(loit.attitude_control.rate_steer_calls == 15);
        assert(std::fabs(g2.motors.steering) > 1.0f);
        assert(g2.motors.throttle < 0.0f);
        ahrs.gyro.z = 0.0f;
    }

    // 4. P1-3: Avoidance stop brakes at 0.40 m/s and passes _thr_capped_* to stop controller
    {
        ModeLoiter loit;
        loit._within_radius = false;
        loit._thr_capped_low = true;
        rover.current_loc.sim_dist_m = 3.0f;
        rover.current_loc.sim_bearing_cd = 0.0f;
        ahrs.yaw_sensor = 0.0f;
        loit.attitude_control.sim_forward_speed = 0.40f;
        g2.avoid.force_zero = true;
        g2.avoid.active = true;
        bool saw_lim_low = false;
        for (int i = 0; i < 25; ++i) {
            g_now_ms += 20;
            loit.update_boat();
            saw_lim_low = saw_lim_low || loit.attitude_control.last_stop_lim_low;
        }
        assert(loit.attitude_control.stop_calls == 25);
        assert(saw_lim_low);
        assert(g2.motors.throttle < 0.0f);
        g2.avoid.force_zero = false;
        g2.avoid.active = false;
    }

    // 5. P2-2: Quiet mode isolates steering from STICK_MIXING inside and outside (non-bailout)
    {
        ModeLoiter loit;
        loit._sampling_phase = ModeLoiter::SamplingPhase::Quiet;
        loit._within_radius = true;
        rover.current_loc.sim_dist_m = 1.0f;
        g_now_ms += 20;
        loit.update_boat();
        assert(loit.stick_mixing_calls == 0);
        assert(std::fabs(g2.motors.steering) < 1e-6f);

        rover.current_loc.sim_dist_m = 5.0f;
        g_now_ms += 20;
        loit.update_boat();
        assert(loit.stick_mixing_calls == 0);
    }
}
'''
        code = (harness
                .replace('CONSTS', consts)
                .replace('CALC_BODY', calc_body)
                .replace('UPDATE_BODY', update_body))
        self.compile_and_run(code)

    def test_auto_sampling_toggles_loiter_quiet_only_while_active(self):
        source = (ROOT / 'Rover/mode_auto.cpp').read_text()
        update_body = function_body(source, 'void ModeAuto::update()')
        exit_mission_body = function_body(source, 'void ModeAuto::exit_mission()')
        harness = r'''
#include <cassert>
#include <cmath>
#include <cstdint>

#define AP_SCRIPTING_ENABLED 1
#define IGNORE_RETURN(x) (void)(x)
#define GCS_SEND_TEXT(...) ((void)0)

struct Location {};
struct HalUtil { bool get_soft_armed() { return true; } } hal_util;
struct { HalUtil *util; } hal{&hal_util};
struct {
    bool get_origin(Location&) { return true; }
    float yaw_sensor = 0.0f;
} ahrs;
namespace AP_Mission { enum { MISSION_RUNNING = 1 }; }
namespace AP_Notify { struct { uint8_t mission_complete = 0; } events; }
struct ModeLoiter {
    enum class SamplingPhase : uint8_t { None = 0, Settle = 1, Quiet = 2 };
};
struct DummyMode {};
struct {
    bool is_boat() { return true; }
    struct { void update() {} } mode_rtl;
    struct {
        ModeLoiter::SamplingPhase phase = ModeLoiter::SamplingPhase::Quiet;
        unsigned updates = 0;
        void set_sampling_phase(ModeLoiter::SamplingPhase p) { phase = p; }
        void update() { updates++; }
    } mode_loiter;
    struct { void update() {} } mode_guided;
    DummyMode mode_acro, mode_manual;
    bool set_mode(DummyMode&, int) { return true; }
} rover;
namespace ModeReason { enum { MISSION_END = 1 }; }
struct {
    struct {
        bool reached_destination() { return false; }
        bool is_fast_waypoint() { return false; }
    } wp_nav;
    struct { void update() {} } mode_circle;
    uint8_t mis_done_behave = 1;
} g2;

struct ModeAuto {
    using Phase = ModeLoiter::SamplingPhase;
    enum class SubMode { WP, HeadingAndSpeed, RTL, Loiter, Sampling, Guided, Stop, NavScriptTime, Circle };
    enum class DoneBehaviour : uint8_t { HOLD = 0, LOITER = 1, ACRO = 2, MANUAL = 3 };
    SubMode _submode = SubMode::Sampling;
    bool waiting_to_start = false;
    bool _reached_heading = false;
    bool trigger_allowed = true;
    float _desired_yaw_cd = 0.0f;
    float _desired_speed = 0.0f;
    unsigned stop_calls = 0;
    unsigned cleanup_calls = 0;
    bool last_cleanup_cancel = false;
    struct { bool check_for_mission_change() { return false; } } mis_change_detector;
    struct { uint32_t start_sent_ms = 0; uint32_t owner_seen_ms = 0; } usv_sample;
    struct { bool done = false; } nav_scripting;

    struct Mission {
        ModeAuto *owner = nullptr;
        explicit Mission(ModeAuto *o) : owner(o) {}
        bool present() { return true; }
        void start_or_resume() {}
        void update() {
            if (owner && owner->_submode == SubMode::Sampling && owner->nav_scripting.done) {
                owner->cleanup_usv_sampling(false);
                owner->_submode = SubMode::WP;
            }
        }
        int state() { return 0; }
        bool restart_current_nav_cmd() { return true; }
    } mission{this};

    bool check_trigger() { return trigger_allowed; }
    void start_stop() { stop_calls++; }
    bool start_loiter() { _submode = SubMode::Loiter; return true; }
    void stop_vehicle() { stop_calls++; }
    void navigate_to_waypoint() {}
    void calc_steering_to_heading(float) {}
    void calc_throttle(float, bool) {}
    float calc_speed_nudge(float s, bool) { return s; }
    static bool is_negative(float v) { return v < 0.0f; }
    void send_guided_position_target() {}
    void cleanup_usv_sampling(bool cancel_active) {
        cleanup_calls++;
        last_cleanup_cancel = cancel_active;
        rover.mode_loiter.set_sampling_phase(Phase::None);
    }
    void update();
    void exit_mission();
};

void ModeAuto::update() UPDATE_BODY
void ModeAuto::exit_mission() EXIT_BODY

int main() {
    using Phase = ModeAuto::Phase;
    ModeAuto mode;

    // 1. Settle phase (before START and before ACCEPTED): phase must be Settle
    mode._submode = ModeAuto::SubMode::Sampling;
    mode.usv_sample.start_sent_ms = 0;
    mode.usv_sample.owner_seen_ms = 0;
    mode.nav_scripting.done = false;
    mode.update();
    assert(rover.mode_loiter.updates == 1);
    assert(rover.mode_loiter.phase == Phase::Settle);

    mode.usv_sample.start_sent_ms = 1234; // START sent, ACCEPTED not yet received
    mode.update();
    assert(rover.mode_loiter.phase == Phase::Settle);

    // 2. Active sampling after ACCEPTED: phase must become Quiet
    mode.usv_sample.owner_seen_ms = 1250;
    mode.update();
    assert(rover.mode_loiter.updates == 3);
    assert(rover.mode_loiter.phase == Phase::Quiet);

    // 3. Real mission.update() transition on done == true clears phase to None
    mode.nav_scripting.done = true;
    mode.update();
    assert(mode._submode == ModeAuto::SubMode::WP);
    assert(rover.mode_loiter.phase == Phase::None);

    // 4. Regular LOITER submode checks trigger guard and clears phase
    mode._submode = ModeAuto::SubMode::Loiter;
    rover.mode_loiter.phase = Phase::Quiet;
    mode.trigger_allowed = false;
    mode.stop_calls = 0;
    mode.update();
    assert(rover.mode_loiter.phase == Phase::None);
    assert(mode.stop_calls == 1);
    assert(rover.mode_loiter.updates == 3);

    // 5. exit_mission while Sampling active sends cancel and clears phase
    mode.trigger_allowed = true;
    mode._submode = ModeAuto::SubMode::Sampling;
    mode.nav_scripting.done = false;
    rover.mode_loiter.phase = Phase::Quiet;
    mode.cleanup_calls = 0;
    mode.exit_mission();
    assert(mode.cleanup_calls == 1);
    assert(mode.last_cleanup_cancel);
    assert(rover.mode_loiter.phase == Phase::None);
}
'''
        code = (harness
                .replace('UPDATE_BODY', update_body)
                .replace('EXIT_BODY', exit_mission_body))
        self.compile_and_run(code)


if __name__ == '__main__':
    unittest.main()
