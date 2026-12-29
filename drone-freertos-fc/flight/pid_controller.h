#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * Cascaded Angle + Rate PID Controller with D-Term LPF & TPA
 * ============================================================================ */

typedef struct {
    float kp;
    float ki;
    float kd;
    float kf;
    float i_max;
    float out_max;
    float d_lpf_hz;
} pid_axis_cfg_t;

typedef struct {
    pid_axis_cfg_t roll_rate;
    pid_axis_cfg_t pitch_rate;
    pid_axis_cfg_t yaw_rate;
    float angle_kp_roll;
    float angle_kp_pitch;
    float tpa_breakpoint;
    float tpa_rate;
} pid_profile_t;

void pid_controller_init(const pid_profile_t *profile);
void pid_controller_reset(void);
void pid_controller_update(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    const fc_nav_setpoint_t *nav,
    fc_flight_mode_t mode,
    bool armed,
    float dt_sec,
    float *out_roll,
    float *out_pitch,
    float *out_yaw
);

#endif /* PID_CONTROLLER_H */
