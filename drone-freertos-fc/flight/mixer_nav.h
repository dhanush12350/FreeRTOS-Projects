#ifndef MIXER_NAV_H
#define MIXER_NAV_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * Quad-X Motor Mixer & Altitude/Position Navigation Controller
 * ============================================================================ */

void mixer_nav_init(void);

void mixer_nav_update_navigation(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    const fc_gps_sample_t *gps,
    const fc_system_status_t *sys,
    float dt_sec,
    fc_nav_setpoint_t *out_nav
);

void mixer_nav_mix_quad_x(
    float throttle,
    float roll,
    float pitch,
    float yaw,
    bool armed,
    fc_mixer_output_t *out_mix
);

#endif /* MIXER_NAV_H */
