// Test-only insert at the top of SITL::Sailboat::update, in an isolated build.
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
#error This experiment requires SITL
#endif
if (motor_connected && skid_steering && getenv("USV_LAB")) {
    static const float wind = atof(getenv("USV_WIND"));
    static const float gain_l = atof(getenv("USV_LEFT"));
    static const float gain_r = atof(getenv("USV_RIGHT"));
    static const float heel = radians(atof(getenv("USV_HEEL")));
    static const float phase = atof(getenv("USV_PHASE"));
    static const float jam_end = atof(getenv("USV_JAM"));
    static const float mag_end = atof(getenv("USV_MAG_END"));
    static const float mag_again = atof(getenv("USV_MAG_AGAIN"));
    static const bool step = atoi(getenv("USV_STEP"));
    static const int fault = atoi(getenv("USV_MAG"));
    static const float current = atof(getenv("USV_CURRENT"));
    static const float dead = atof(getenv("USV_DEAD"));
    static const float offset = atof(getenv("USV_OFFSET"));
    static const bool blocked = atoi(getenv("USV_BLOCK"));
    static const bool gust = atoi(getenv("USV_GUST"));
    static uint32_t seed;
    static float noise;
    static float omega, motor_l, motor_r;
    static uint64_t start_us, next_us;
    static FILE *trace = fopen("truth.csv", "w");
    const float dt = frame_time_us * 1.0e-6f;
    const int left = input.servos[0] ? input.servos[0] : 1500;
    const int right = input.servos[2] ? input.servos[2] : 1500;
    if (!start_us && hal.util->get_soft_armed() && (abs(left-1500) > 3 || abs(right-1500) > 3)) {
        start_us = time_now_us;
        fprintf(trace, "t,sim_s,n,e,vn,ve,yaw,rate,roll,left,right,wind,force_l,force_r,mag,fault,jam\n");
    }
    const float t = start_us ? (time_now_us - start_us) * 1.0e-6f : 0;
    const float ramp = step ? float(t >= 12 && t < 42) : constrain_float((t - 4) / 2, 0, 1);
    if (gust && start_us && time_now_us >= next_us) {
        if (!seed) {
            seed = 1 + unsigned(phase * 1000);
        }
        seed = 1664525U * seed + 1013904223U;
        noise = 0.94f * noise + 0.06f * (float(seed >> 8) / 8388608 - 1);
    }
    const float east_wind = ramp * wind * (1 + 0.18f * sinf(0.51f*t+phase) + 0.10f * sinf(1.37f*t+2*phase) + 2 * noise);
    const auto thrust = [](int pwm) {
        const float x = constrain_float((pwm - 1500)*0.002f, -1, 1);
        return 22.0f * copysignf(MAX(0.0f, fabsf(x)-dead)/(1-dead), x);
    };
    // Heel moves the centre of mass to starboard and reduces port immersion.
    const float bias = sinf(heel);
    const float y_cg = 0.18f * bias;
    const bool stuck = t >= 8 && t < jam_end;
    const float cmd_l = stuck ? 3.0f : (start_us ? thrust(left)*gain_l*(1 - MAX(bias, 0.0f)) : 0);
    const float cmd_r = stuck ? -3.0f : (start_us ? thrust(right)*gain_r*(1 + MIN(bias, 0.0f)) : 0);
    motor_l += (cmd_l - motor_l) * dt / 0.18f;
    motor_r += (cmd_r - motor_r) * dt / 0.18f;
    float roll, pitch, yaw;
    dcm.to_euler(&roll, &pitch, &yaw);
    const float c = cosf(yaw);
    const float s = sinf(yaw);
    const float u = c*velocity_ef.x + s*velocity_ef.y;
    const float v = -s*velocity_ef.x + c*velocity_ef.y;
    const float ax = s*east_wind - u;
    const float ay = c*east_wind - v;
    const float fx = 0.6125f * 0.030f * ax * fabsf(ax);
    const float fy = 0.6125f * 0.055f * ay * fabsf(ay);
    const float through_u = u - s * current * ramp;
    const float through_v = v - c * current * ramp;
    const float surge = motor_l + motor_r + fx - (5 + 4*fabsf(through_u))*through_u;
    const float sway = fy - (10 + 18*fabsf(through_v))*through_v;
    const float torque = 0.18f*(motor_l - motor_r) + y_cg*(motor_l + motor_r) +
                         0.065f*fy - (1.35f + 0.85f*fabsf(omega))*omega;
    omega += torque * dt / 0.58f;
    const float roll_rate = (heel-roll) / 0.65f;
    gyro = Vector3f(roll_rate, sinf(roll)*omega, cosf(roll)*omega);
    dcm.from_euler(roll + dt*roll_rate, 0, yaw + dt*omega);
    Vector3f a((c*surge - s*sway)/12, (s*surge + c*sway)/12, 0);
    // A lateral impulse early in the leg creates capture error without changing GPS truth.
    if (t >= 1 && t < 3) {
        a.y += offset;
    }
    if (blocked && t >= 8) {
        a = -velocity_ef / 0.3f;
    }
    accel_body = dcm.transposed() * (a + Vector3f(0, 0, -GRAVITY_MSS));
    velocity_ef += a * dt;
    position += (velocity_ef * dt).todouble();
    update_position();
    time_advance();
    update_mag_field_bf();
    const bool injected = fault && t >= 20 && (is_zero(mag_end) || t < mag_end || (mag_again > 0 && t >= mag_again));
    if (injected && fault != 3) {
        Vector3f field = dcm * mag_bf;
        field.xy().rotate(radians(165.0f));
        if (fault == 1) {
            field *= 2292.0f / field.length();
        }
        mag_bf = dcm.transposed() * field;
    }
    // Separate estimator stress test, with a healthy compass and no physical yaw impulse.
    if (injected && fault == 3 && !getenv("USV_RESET_DUE")) {
        setenv("USV_RESET_DUE", "1", 1);
    }
    if (start_us && time_now_us >= next_us) {
        const auto pos = get_position_relhome();
        fprintf(trace, "%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%d,%d,%.3f,%.4f,%.4f,%.1f,%d,%d\n",
                t, time_now_us*1.0e-6, pos.x, pos.y, velocity_ef.x, velocity_ef.y, degrees(yaw), degrees(omega),
                degrees(roll), left, right, east_wind, motor_l, motor_r, mag_bf.length(), int(injected), int(stuck));
        fflush(trace);
        next_us = time_now_us + 99000;
    }
    return;
}
