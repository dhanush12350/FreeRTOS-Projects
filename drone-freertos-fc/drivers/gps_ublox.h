#ifndef GPS_UBLOX_H
#define GPS_UBLOX_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * u-blox UBX Binary Protocol GPS Driver (NAV-PVT)
 * ============================================================================ */

void gps_ublox_init(uint8_t uart_port);
bool gps_ublox_poll(fc_gps_sample_t *out_sample);
bool gps_ublox_has_3d_fix(const fc_gps_sample_t *sample);

#endif /* GPS_UBLOX_H */
