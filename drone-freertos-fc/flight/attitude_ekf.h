#ifndef ATTITUDE_EKF_H
#define ATTITUDE_EKF_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * Quaternion Attitude Estimator & Vertical Altitude Kalman Filter
 * ============================================================================ */

typedef struct {
    float kp_acc;
    float ki_acc;
    float alt_q_pos;
    float alt_q_vel;
    float alt_r_baro;
} ekf_tuning_t;

void attitude_ekf_init(const ekf_tuning_t *tuning);
void attitude_ekf_reset(void);
void attitude_ekf_update_imu(const fc_imu_sample_t *imu, float dt_sec);
void attitude_ekf_update_baro(const fc_baro_sample_t *baro, float dt_sec);
void attitude_ekf_get_state(fc_attitude_state_t *out_state);

#endif /* ATTITUDE_EKF_H */
