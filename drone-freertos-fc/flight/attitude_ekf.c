#include "attitude_ekf.h"
#include <math.h>
#include <string.h>

#define RAD_TO_DEG  57.29577951308232f
#define GRAVITY_MSS 9.80665f

static ekf_tuning_t s_tune = {
    .kp_acc     = 1.8f,
    .ki_acc     = 0.04f,
    .alt_q_pos  = 0.02f,
    .alt_q_vel  = 0.15f,
    .alt_r_baro = 0.65f
};

static quatf_t s_q = { 1.0f, 0.0f, 0.0f, 0.0f };
static vec3f_t s_int_err = { 0.0f, 0.0f, 0.0f };
static vec3f_t s_rates_dps = { 0.0f, 0.0f, 0.0f };
static float   s_roll_deg = 0.0f;
static float   s_pitch_deg = 0.0f;
static float   s_yaw_deg = 0.0f;
static uint32_t s_last_ts_us = 0U;

/* 2-state vertical Kalman filter: [alt_m, vel_z_mps] */
static float s_alt_m = 0.0f;
static float s_vel_z_mps = 0.0f;
static float s_p00 = 1.0f, s_p01 = 0.0f;
static float s_p10 = 0.0f, s_p11 = 1.0f;
static float s_earth_acc_z = 0.0f;

static void normalize_quat(quatf_t *q)
{
    float norm = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (norm < 1e-6f) {
        q->w = 1.0f; q->x = 0.0f; q->y = 0.0f; q->z = 0.0f;
        return;
    }
    float inv = 1.0f / norm;
    q->w *= inv;
    q->x *= inv;
    q->y *= inv;
    q->z *= inv;
}

static void quat_to_euler(const quatf_t *q, float *roll_deg, float *pitch_deg, float *yaw_deg)
{
    float sinr_cosp = 2.0f * (q->w * q->x + q->y * q->z);
    float cosr_cosp = 1.0f - 2.0f * (q->x * q->x + q->y * q->y);
    *roll_deg = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;

    float sinp = 2.0f * (q->w * q->y - q->z * q->x);
    if (fabsf(sinp) >= 1.0f) {
        *pitch_deg = copysignf(90.0f, sinp);
    } else {
        *pitch_deg = asinf(sinp) * RAD_TO_DEG;
    }

    float siny_cosp = 2.0f * (q->w * q->z + q->x * q->y);
    float cosy_cosp = 1.0f - 2.0f * (q->y * q->y + q->z * q->z);
    *yaw_deg = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG;
}

void attitude_ekf_init(const ekf_tuning_t *tuning)
{
    if (tuning != NULL) {
        s_tune = *tuning;
    }
    attitude_ekf_reset();
}

void attitude_ekf_reset(void)
{
    s_q = (quatf_t){ 1.0f, 0.0f, 0.0f, 0.0f };
    s_int_err = (vec3f_t){ 0.0f, 0.0f, 0.0f };
    s_rates_dps = (vec3f_t){ 0.0f, 0.0f, 0.0f };
    s_roll_deg = 0.0f;
    s_pitch_deg = 0.0f;
    s_yaw_deg = 0.0f;
    s_alt_m = 0.0f;
    s_vel_z_mps = 0.0f;
    s_p00 = 1.0f; s_p01 = 0.0f;
    s_p10 = 0.0f; s_p11 = 1.0f;
    s_earth_acc_z = 0.0f;
}

void attitude_ekf_update_imu(const fc_imu_sample_t *imu, float dt_sec)
{
    if (imu == NULL || !imu->valid || dt_sec <= 0.0f || dt_sec > 0.05f) {
        return;
    }

    float gx = imu->gyro_rad_s.x;
    float gy = imu->gyro_rad_s.y;
    float gz = imu->gyro_rad_s.z;

    s_rates_dps.x = gx * RAD_TO_DEG;
    s_rates_dps.y = gy * RAD_TO_DEG;
    s_rates_dps.z = gz * RAD_TO_DEG;
    s_last_ts_us = imu->timestamp_us;

    /* Accelerometer magnitude gating (reject high-G maneuvers/vibrations) */
    float ax = imu->accel_m_s2.x;
    float ay = imu->accel_m_s2.y;
    float az = imu->accel_m_s2.z;
    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);

    if (acc_norm > (0.65f * GRAVITY_MSS) && acc_norm < (1.35f * GRAVITY_MSS)) {
        float inv_norm = 1.0f / acc_norm;
        ax *= inv_norm;
        ay *= inv_norm;
        az *= inv_norm;

        /* Estimated gravity vector in body frame from quaternion */
        float vx = 2.0f * (s_q.x * s_q.z - s_q.w * s_q.y);
        float vy = 2.0f * (s_q.w * s_q.x + s_q.y * s_q.z);
        float vz = s_q.w * s_q.w - s_q.x * s_q.x - s_q.y * s_q.y + s_q.z * s_q.z;

        /* Cross product error between measured and estimated gravity */
        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        s_int_err.x += s_tune.ki_acc * ex * dt_sec;
        s_int_err.y += s_tune.ki_acc * ey * dt_sec;
        s_int_err.z += s_tune.ki_acc * ez * dt_sec;

        gx += s_tune.kp_acc * ex + s_int_err.x;
        gy += s_tune.kp_acc * ey + s_int_err.y;
        gz += s_tune.kp_acc * ez + s_int_err.z;
    }

    /* Quaternion derivative integration */
    float half_dt = 0.5f * dt_sec;
    float qw = s_q.w, qx = s_q.x, qy = s_q.y, qz = s_q.z;

    s_q.w += (-qx * gx - qy * gy - qz * gz) * half_dt;
    s_q.x += ( qw * gx + qy * gz - qz * gy) * half_dt;
    s_q.y += ( qw * gy - qx * gz + qz * gx) * half_dt;
    s_q.z += ( qw * gz + qx * gy - qy * gx) * half_dt;

    normalize_quat(&s_q);
    quat_to_euler(&s_q, &s_roll_deg, &s_pitch_deg, &s_yaw_deg);

    /* Rotate body accel onto earth Z-axis for vertical prediction */
    float r20 = 2.0f * (s_q.x * s_q.z - s_q.w * s_q.y);
    float r21 = 2.0f * (s_q.w * s_q.x + s_q.y * s_q.z);
    float r22 = s_q.w * s_q.w - s_q.x * s_q.x - s_q.y * s_q.y + s_q.z * s_q.z;
    float az_earth = r20 * imu->accel_m_s2.x + r21 * imu->accel_m_s2.y + r22 * imu->accel_m_s2.z;
    s_earth_acc_z = az_earth - GRAVITY_MSS;

    /* Vertical Kalman prediction step */
    s_alt_m += s_vel_z_mps * dt_sec + 0.5f * s_earth_acc_z * dt_sec * dt_sec;
    s_vel_z_mps += s_earth_acc_z * dt_sec;

    float dt2 = dt_sec * dt_sec;
    s_p00 += dt_sec * (s_p10 + s_p01) + dt2 * s_p11 + s_tune.alt_q_pos * dt_sec;
    s_p01 += dt_sec * s_p11;
    s_p10 += dt_sec * s_p11;
    s_p11 += s_tune.alt_q_vel * dt_sec;
}

void attitude_ekf_update_baro(const fc_baro_sample_t *baro, float dt_sec)
{
    (void)dt_sec;
    if (baro == NULL || !baro->valid) {
        return;
    }

    float y = baro->altitude_m - s_alt_m;
    float s = s_p00 + s_tune.alt_r_baro;
    if (s < 1e-5f) {
        return;
    }

    float k0 = s_p00 / s;
    float k1 = s_p10 / s;

    s_alt_m     += k0 * y;
    s_vel_z_mps += k1 * y;

    float p00_temp = s_p00;
    float p01_temp = s_p01;

    s_p00 -= k0 * p00_temp;
    s_p01 -= k0 * p01_temp;
    s_p10 -= k1 * p00_temp;
    s_p11 -= k1 * p01_temp;
}

void attitude_ekf_get_state(fc_attitude_state_t *out_state)
{
    if (out_state == NULL) {
        return;
    }
    out_state->timestamp_us    = s_last_ts_us;
    out_state->q               = s_q;
    out_state->roll_deg        = s_roll_deg;
    out_state->pitch_deg       = s_pitch_deg;
    out_state->yaw_deg         = s_yaw_deg;
    out_state->rates_dps       = s_rates_dps;
    out_state->gyro_bias_rad_s = s_int_err;
    out_state->alt_rel_m       = s_alt_m;
    out_state->climb_rate_mps  = s_vel_z_mps;
}
