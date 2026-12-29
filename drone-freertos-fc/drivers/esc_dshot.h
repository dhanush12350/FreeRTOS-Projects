#ifndef ESC_DSHOT_H
#define ESC_DSHOT_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_config.h"

/* ============================================================================
 * DShot600 Digital ESC Protocol Driver
 * ============================================================================ */

#define DSHOT_FRAME_BITS            16U
#define DSHOT_DMA_BUF_LEN           (DSHOT_FRAME_BITS + 2U)

typedef enum {
    DSHOT_CMD_MOTOR_STOP = 0,
    DSHOT_CMD_BEEP1      = 1,
    DSHOT_CMD_BEEP2      = 2,
    DSHOT_CMD_BEEP3      = 3,
    DSHOT_CMD_SPIN_DIR_1 = 7,
    DSHOT_CMD_SPIN_DIR_2 = 8,
    DSHOT_CMD_3D_OFF     = 9,
    DSHOT_CMD_SAVE_SETTINGS = 12
} dshot_special_cmd_t;

void esc_dshot_init(void);
uint16_t esc_dshot_build_packet(uint16_t throttle_11bit, bool telemetry_req);
void esc_dshot_write_motors(const uint16_t dshot_cmds[FC_MOTOR_COUNT], bool armed);
void esc_dshot_send_special_cmd(dshot_special_cmd_t cmd, uint8_t repeat_count);

#endif /* ESC_DSHOT_H */
