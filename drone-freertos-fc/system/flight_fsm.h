#ifndef FLIGHT_FSM_H
#define FLIGHT_FSM_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * Flight State Machine, Pre-Arm Safety Checks & Battery Monitor
 * ============================================================================ */

void flight_fsm_init(void);
void flight_fsm_update(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    const fc_gps_sample_t *gps,
    bool imu_ok,
    bool baro_ok,
    float dt_sec,
    uint32_t now_ms,
    fc_system_status_t *out_status
);
void flight_fsm_set_fault(fc_fault_flags_t fault);
void flight_fsm_clear_fault(fc_fault_flags_t fault);

#endif /* FLIGHT_FSM_H */
