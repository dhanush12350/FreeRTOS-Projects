#ifndef RC_CRSF_H
#define RC_CRSF_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * TBS Crossfire / ExpressLRS (CRSF) Serial Receiver Driver
 * ============================================================================ */

void rc_crsf_init(uint8_t uart_port);
bool rc_crsf_poll(fc_rc_command_t *out_cmd, uint32_t now_ms);

#endif /* RC_CRSF_H */
