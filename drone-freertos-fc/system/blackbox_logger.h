#ifndef BLACKBOX_LOGGER_H
#define BLACKBOX_LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * High-Speed Flight Data Blackbox Ring-Buffer Logger
 * ============================================================================ */

void blackbox_logger_init(void);
bool blackbox_logger_push(const fc_blackbox_frame_t *frame);
uint32_t blackbox_logger_flush_batch(uint32_t max_frames);
uint32_t blackbox_logger_get_dropped_count(void);

#endif /* BLACKBOX_LOGGER_H */
