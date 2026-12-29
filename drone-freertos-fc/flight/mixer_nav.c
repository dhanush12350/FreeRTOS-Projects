#include "mixer_nav.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD          0.017453292519943295f
#define EARTH_RADIUS_M      6371000.0

/* Quad-X mixing table:
 * M1 (Front-Right, CCW): +T - R + P + Y
 * M2 (Rear-Right,  CW ): +T - R - P - Y
 * M3 (Rear-Left,   CCW): +T + R - P + Y
 * M4 (Front-Left,  CW ): +T + R + P - Y
 */
static const float s_mix_table[FC_MOTOR_COUNT][4] = {
    { 1.0f, -1.0f,  1.0f,  1.0f },
    { 1.0f, -1.0f, -1.0f, -1.0f },
    { 1.0f,  1.0f, -1.0f,  1.0f },
    { 1.0f,  1.0f,  1.0f, -1.0f }
};

static float s_alt_target_m = 0.0f;
static float s_alt_int = 0.0f;
static float s_hover_throttle = 0.42f;
static double s_hold_lat_deg = 0.0;
static double s_hold_lon_deg = 0.0;
static bool s_hold_pos_locked = false;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void mixer_nav_init(void)
{
    s_alt_target_m = 0.0f;
    s_alt_int = 0.0f;
    s_hover_throttle = 0.42f;
    s_hold_pos_locked = false;
}

void mixer_nav_update_navigation(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    const fc_gps_sample_t *gps,
    const fc_system_status_t *sys,
    float dt_sec,
    fc_nav_setpoint_t *out_nav)
{
    if (rc == NULL || att == NULL || sys == NULL || out_nav == NULL || dt_sec <= 0.0f) {
        return;
    }

    memset(out_nav, 0, sizeof(*out_nav));

    if (sys->arm_state != ARM_STATE_ARMED) {
        s_alt_target_m = att->alt_rel_m;
        s_alt_int = 0.0f;
        s_hold_pos_locked = false;
        return;
    }

    fc_flight_mode_t mode = sys->flight_mode;

    /* Altitude hold / RTH / Failsafe land vertical control */
    if (mode == FLIGHT_MODE_ALT_HOLD || mode == FLIGHT_MODE_POS_HOLD ||
        mode == FLIGHT_MODE_RTH || mode == FLIGHT_MODE_FAILSAFE_LAND) {

        out_nav->alt_hold_active = true;

        if (mode == FLIGHT_MODE_FAILSAFE_LAND) {
            out_nav->target_climb_mps = -0.8f;
            s_alt_target_m += out_nav->target_climb_mps * dt_sec;
        } else if (mode == FLIGHT_MODE_RTH) {
            if (s_alt_target_m < FC_NAV_RTH_ALTITUDE_M) {
                s_alt_target_m += 1.5f * dt_sec;
            }
            out_nav->target_climb_mps = clampf((s_alt_target_m - att->alt_rel_m) * 1.2f, -1.5f, 2.0f);
        } else {
            /* Pilot throttle stick commands climb/descent rate around center */
            float thr_centered = rc->throttle - 0.5f;
            if (fabsf(thr_centered) > 0.08f) {
                float climb = (thr_centered > 0.0f ? (thr_centered - 0.08f) : (thr_centered + 0.08f)) / 0.42f;
                out_nav->target_climb_mps = climb * FC_NAV_MAX_CLIMB_RATE_MPS;
                s_alt_target_m = att->alt_rel_m + out_nav->target_climb_mps * 0.25f;
            } else {
                out_nav->target_climb_mps = clampf((s_alt_target_m - att->alt_rel_m) * 1.0f, -1.5f, 1.5f);
            }
        }

        out_nav->target_alt_m = s_alt_target_m;

        float vel_err = out_nav->target_climb_mps - att->climb_rate_mps;
        s_alt_int = clampf(s_alt_int + 0.08f * vel_err * dt_sec, -0.18f, 0.18f);
        (void)s_hover_throttle;
    }

    /* Horizontal GPS Position Hold / RTH */
    if ((mode == FLIGHT_MODE_POS_HOLD || mode == FLIGHT_MODE_RTH) &&
        gps != NULL && gps->valid && gps->fix_type >= 3U) {

        if (mode == FLIGHT_MODE_RTH && sys->home_set) {
            s_hold_lat_deg = sys->home_lat_deg;
            s_hold_lon_deg = sys->home_lon_deg;
            s_hold_pos_locked = true;
        } else if (!s_hold_pos_locked || fabsf(rc->roll) > 0.05f || fabsf(rc->pitch) > 0.05f) {
            s_hold_lat_deg = gps->lat_deg;
            s_hold_lon_deg = gps->lon_deg;
            s_hold_pos_locked = true;
        }

        if (s_hold_pos_locked && fabsf(rc->roll) <= 0.05f && fabsf(rc->pitch) <= 0.05f) {
            double dlat_rad = (s_hold_lat_deg - gps->lat_deg) * (double)DEG_TO_RAD;
            double dlon_rad = (s_hold_lon_deg - gps->lon_deg) * (double)DEG_TO_RAD;
            float err_n_m = (float)(dlat_rad * EARTH_RADIUS_M);
            float err_e_m = (float)(dlon_rad * EARTH_RADIUS_M * cos(gps->lat_deg * (double)DEG_TO_RAD));

            float vel_n_sp = clampf(err_n_m * 0.6f, -FC_NAV_MAX_HORIZ_SPEED_MPS, FC_NAV_MAX_HORIZ_SPEED_MPS);
            float vel_e_sp = clampf(err_e_m * 0.6f, -FC_NAV_MAX_HORIZ_SPEED_MPS, FC_NAV_MAX_HORIZ_SPEED_MPS);

            float accel_n = (vel_n_sp - gps->vel_north_mps) * 2.2f;
            float accel_e = (vel_e_sp - gps->vel_east_mps)  * 2.2f;

            float yaw_rad = att->yaw_deg * DEG_TO_RAD;
            float cos_y = cosf(yaw_rad);
            float sin_y = sinf(yaw_rad);

            float accel_fwd   =  accel_n * cos_y + accel_e * sin_y;
            float accel_right = -accel_n * sin_y + accel_e * cos_y;

            out_nav->target_pitch_deg = clampf(-accel_fwd * 3.0f,   -FC_NAV_MAX_TILT_DEG, FC_NAV_MAX_TILT_DEG);
            out_nav->target_roll_deg  = clampf( accel_right * 3.0f, -FC_NAV_MAX_TILT_DEG, FC_NAV_MAX_TILT_DEG);
            out_nav->pos_hold_active  = true;
        }
    } else {
        s_hold_pos_locked = false;
    }
}

void mixer_nav_mix_quad_x(
    float throttle,
    float roll,
    float pitch,
    float yaw,
    bool armed,
    fc_mixer_output_t *out_mix)
{
    if (out_mix == NULL) {
        return;
    }

    out_mix->roll_cmd     = roll;
    out_mix->pitch_cmd    = pitch;
    out_mix->yaw_cmd      = yaw;
    out_mix->throttle_cmd = throttle;
    out_mix->saturated    = false;

    if (!armed) {
        for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
            out_mix->motor_norm[m] = 0.0f;
            out_mix->dshot_out[m]  = FC_DSHOT_DISARMED_CMD;
        }
        return;
    }

    float base_thr = clampf(throttle, FC_MOTOR_IDLE_THROTTLE, FC_MOTOR_MAX_THROTTLE);
    float raw[FC_MOTOR_COUNT];
    float min_m = 10.0f;
    float max_m = -10.0f;

    for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
        raw[m] = base_thr * s_mix_table[m][0]
               + roll     * s_mix_table[m][1]
               + pitch    * s_mix_table[m][2]
               + yaw      * s_mix_table[m][3];
        if (raw[m] < min_m) min_m = raw[m];
        if (raw[m] > max_m) max_m = raw[m];
    }

    /* Airmode-style desaturation: shift or scale to preserve attitude authority */
    if (max_m > FC_MOTOR_MAX_THROTTLE) {
        float shift = max_m - FC_MOTOR_MAX_THROTTLE;
        for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
            raw[m] -= shift;
        }
        out_mix->saturated = true;
    } else if (min_m < FC_MOTOR_IDLE_THROTTLE) {
        float shift = FC_MOTOR_IDLE_THROTTLE - min_m;
        for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
            raw[m] += shift;
        }
        out_mix->saturated = true;
    }

    for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
        float clamped = clampf(raw[m], FC_MOTOR_IDLE_THROTTLE, FC_MOTOR_MAX_THROTTLE);
        out_mix->motor_norm[m] = clamped;
        uint16_t dshot = (uint16_t)(FC_DSHOT_MIN_CMD + clamped * (float)(FC_DSHOT_MAX_CMD - FC_DSHOT_MIN_CMD));
        out_mix->dshot_out[m] = dshot;
    }
}
