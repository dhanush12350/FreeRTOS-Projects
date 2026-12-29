#include "pid_controller.h"
#include <math.h>
#include <string.h>

#define M_PI_F 3.14159265358979323846f

typedef struct {
    float integral;
    float prev_meas;
    float prev_setpoint;
    float d_lpf_state;
} pid_axis_state_t;

static pid_profile_t s_cfg = {
    .roll_rate  = { .kp = 0.0022f, .ki = 0.0035f, .kd = 0.000042f, .kf = 0.0004f, .i_max = 0.35f, .out_max = 0.65f, .d_lpf_hz = 90.0f },
    .pitch_rate = { .kp = 0.0024f, .ki = 0.0038f, .kd = 0.000045f, .kf = 0.0004f, .i_max = 0.35f, .out_max = 0.65f, .d_lpf_hz = 90.0f },
    .yaw_rate   = { .kp = 0.0035f, .ki = 0.0040f, .kd = 0.000000f, .kf = 0.0002f, .i_max = 0.30f, .out_max = 0.50f, .d_lpf_hz = 45.0f },
    .angle_kp_roll  = 5.5f,
    .angle_kp_pitch = 5.5f,
    .tpa_breakpoint = 0.55f,
    .tpa_rate       = 0.35f
};

static pid_axis_state_t s_roll_st;
static pid_axis_state_t s_pitch_st;
static pid_axis_state_t s_yaw_st;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float compute_pt1_alpha(float cutoff_hz, float dt_sec)
{
    if (cutoff_hz <= 0.0f || dt_sec <= 0.0f) {
        return 1.0f;
    }
    float rc = 1.0f / (2.0f * M_PI_F * cutoff_hz);
    return dt_sec / (rc + dt_sec);
}

static float step_rate_pid(
    const pid_axis_cfg_t *cfg,
    pid_axis_state_t *st,
    float setpoint_dps,
    float meas_dps,
    float tpa_scale,
    bool allow_i_term,
    float dt_sec)
{
    float err = setpoint_dps - meas_dps;

    /* Proportional */
    float p_term = cfg->kp * tpa_scale * err;

    /* Integral with anti-windup */
    if (allow_i_term) {
        st->integral += cfg->ki * err * dt_sec;
        st->integral = clampf(st->integral, -cfg->i_max, cfg->i_max);
    } else {
        st->integral *= 0.98f;
    }

    /* Derivative-on-measurement to avoid setpoint kick, filtered with PT1 */
    float d_raw = -(meas_dps - st->prev_meas) / dt_sec;
    st->prev_meas = meas_dps;
    float alpha = compute_pt1_alpha(cfg->d_lpf_hz, dt_sec);
    st->d_lpf_state += alpha * (d_raw - st->d_lpf_state);
    float d_term = cfg->kd * tpa_scale * st->d_lpf_state;

    /* Feedforward on setpoint derivative */
    float ff_raw = (setpoint_dps - st->prev_setpoint) / dt_sec;
    st->prev_setpoint = setpoint_dps;
    float ff_term = cfg->kf * ff_raw;

    float out = p_term + st->integral + d_term + ff_term;
    return clampf(out, -cfg->out_max, cfg->out_max);
}

void pid_controller_init(const pid_profile_t *profile)
{
    if (profile != NULL) {
        s_cfg = *profile;
    }
    pid_controller_reset();
}

void pid_controller_reset(void)
{
    memset(&s_roll_st, 0, sizeof(s_roll_st));
    memset(&s_pitch_st, 0, sizeof(s_pitch_st));
    memset(&s_yaw_st, 0, sizeof(s_yaw_st));
}

void pid_controller_update(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    const fc_nav_setpoint_t *nav,
    fc_flight_mode_t mode,
    bool armed,
    float dt_sec,
    float *out_roll,
    float *out_pitch,
    float *out_yaw)
{
    if (!armed || rc == NULL || att == NULL || dt_sec <= 0.0f) {
        pid_controller_reset();
        if (out_roll)  *out_roll = 0.0f;
        if (out_pitch) *out_pitch = 0.0f;
        if (out_yaw)   *out_yaw = 0.0f;
        return;
    }

    float sp_roll_dps = 0.0f;
    float sp_pitch_dps = 0.0f;
    float sp_yaw_dps = rc->yaw * FC_MAX_YAW_RATE_DPS;

    if (mode == FLIGHT_MODE_ACRO) {
        sp_roll_dps  = rc->roll  * FC_MAX_ROLL_RATE_DPS;
        sp_pitch_dps = rc->pitch * FC_MAX_PITCH_RATE_DPS;
    } else if (mode == FLIGHT_MODE_ANGLE || mode == FLIGHT_MODE_ALT_HOLD) {
        float target_roll_deg  = rc->roll  * FC_MAX_TILT_ANGLE_DEG;
        float target_pitch_deg = rc->pitch * FC_MAX_TILT_ANGLE_DEG;
        sp_roll_dps  = clampf((target_roll_deg  - att->roll_deg)  * s_cfg.angle_kp_roll,  -FC_MAX_ROLL_RATE_DPS,  FC_MAX_ROLL_RATE_DPS);
        sp_pitch_dps = clampf((target_pitch_deg - att->pitch_deg) * s_cfg.angle_kp_pitch, -FC_MAX_PITCH_RATE_DPS, FC_MAX_PITCH_RATE_DPS);
    } else if (mode == FLIGHT_MODE_POS_HOLD || mode == FLIGHT_MODE_RTH || mode == FLIGHT_MODE_FAILSAFE_LAND) {
        float target_roll_deg  = (nav != NULL && nav->pos_hold_active) ? nav->target_roll_deg  : (rc->roll  * FC_MAX_TILT_ANGLE_DEG);
        float target_pitch_deg = (nav != NULL && nav->pos_hold_active) ? nav->target_pitch_deg : (rc->pitch * FC_MAX_TILT_ANGLE_DEG);
        sp_roll_dps  = clampf((target_roll_deg  - att->roll_deg)  * s_cfg.angle_kp_roll,  -FC_MAX_ROLL_RATE_DPS,  FC_MAX_ROLL_RATE_DPS);
        sp_pitch_dps = clampf((target_pitch_deg - att->pitch_deg) * s_cfg.angle_kp_pitch, -FC_MAX_PITCH_RATE_DPS, FC_MAX_PITCH_RATE_DPS);
    }

    /* Throttle PID Attenuation (TPA) above breakpoint */
    float tpa_scale = 1.0f;
    if (rc->throttle > s_cfg.tpa_breakpoint) {
        float excess = (rc->throttle - s_cfg.tpa_breakpoint) / (1.0f - s_cfg.tpa_breakpoint);
        tpa_scale = 1.0f - (s_cfg.tpa_rate * clampf(excess, 0.0f, 1.0f));
    }

    bool allow_i = (rc->throttle > 0.08f);

    float r_cmd = step_rate_pid(&s_cfg.roll_rate,  &s_roll_st,  sp_roll_dps,  att->rates_dps.x, tpa_scale, allow_i, dt_sec);
    float p_cmd = step_rate_pid(&s_cfg.pitch_rate, &s_pitch_st, sp_pitch_dps, att->rates_dps.y, tpa_scale, allow_i, dt_sec);
    float y_cmd = step_rate_pid(&s_cfg.yaw_rate,   &s_yaw_st,   sp_yaw_dps,   att->rates_dps.z, 1.0f,      allow_i, dt_sec);

    if (out_roll)  *out_roll  = r_cmd;
    if (out_pitch) *out_pitch = p_cmd;
    if (out_yaw)   *out_yaw   = y_cmd;
}
