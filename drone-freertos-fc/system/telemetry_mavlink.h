#ifndef TELEMETRY_MAVLINK_H
#define TELEMETRY_MAVLINK_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * Lightweight MAVLink v1/v2 Compatible Telemetry Framer
 * ============================================================================ */

void telemetry_mavlink_init(uint8_t uart_port);
void telemetry_mavlink_send_heartbeat(const fc_system_status_t *sys);
void telemetry_mavlink_send_attitude(const fc_attitude_state_t *att, uint32_t boot_ms);
void telemetry_mavlink_send_sys_status(const fc_system_status_t *sys);
void telemetry_mavlink_send_gps(const fc_gps_sample_t *gps, uint32_t boot_ms);

#endif /* TELEMETRY_MAVLINK_H */
