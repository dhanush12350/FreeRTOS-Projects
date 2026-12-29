#ifndef CLI_CONFIG_H
#define CLI_CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * Interactive UART CLI Shell for Diagnostics & Parameter Inspection
 * ============================================================================ */

void cli_config_init(uint8_t uart_port);
void cli_config_poll(const fc_system_status_t *sys, const fc_attitude_state_t *att);

#endif /* CLI_CONFIG_H */
