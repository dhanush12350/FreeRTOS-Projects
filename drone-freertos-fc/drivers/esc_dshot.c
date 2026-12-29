#include "esc_dshot.h"
#include "hal_bsp.h"
#include <string.h>

/* Timer CCR duty-cycle ticks for DShot600 (1.67 us bit period) */
#define DSHOT_BIT_0_CCR     14U
#define DSHOT_BIT_1_CCR     28U

static uint16_t s_dma_frames[FC_MOTOR_COUNT * DSHOT_DMA_BUF_LEN];
static bool s_initialized = false;

static void encode_packet_to_dma(uint16_t packet, uint16_t *out_dma)
{
    for (uint8_t i = 0U; i < DSHOT_FRAME_BITS; i++) {
        uint8_t bit = (uint8_t)((packet >> (15U - i)) & 0x01U);
        out_dma[i] = (bit != 0U) ? DSHOT_BIT_1_CCR : DSHOT_BIT_0_CCR;
    }
    /* Two trailing zero-duty slots to hold line low between frames */
    out_dma[DSHOT_FRAME_BITS]     = 0U;
    out_dma[DSHOT_FRAME_BITS + 1] = 0U;
}

void esc_dshot_init(void)
{
    memset(s_dma_frames, 0, sizeof(s_dma_frames));
    s_initialized = true;

    uint16_t zero_cmds[FC_MOTOR_COUNT] = { 0U, 0U, 0U, 0U };
    esc_dshot_write_motors(zero_cmds, false);
}

uint16_t esc_dshot_build_packet(uint16_t throttle_11bit, bool telemetry_req)
{
    if (throttle_11bit > FC_DSHOT_MAX_CMD) {
        throttle_11bit = FC_DSHOT_MAX_CMD;
    }

    uint16_t packet = (uint16_t)((throttle_11bit << 1) | (telemetry_req ? 1U : 0U));
    uint16_t csum = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0FU;
    return (uint16_t)((packet << 4) | csum);
}

void esc_dshot_write_motors(const uint16_t dshot_cmds[FC_MOTOR_COUNT], bool armed)
{
    if (!s_initialized || dshot_cmds == NULL) {
        return;
    }

    for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
        uint16_t cmd = armed ? dshot_cmds[m] : FC_DSHOT_DISARMED_CMD;
        if (armed && cmd > 0U && cmd < FC_DSHOT_MIN_CMD) {
            cmd = FC_DSHOT_MIN_CMD;
        }
        uint16_t pkt = esc_dshot_build_packet(cmd, false);
        encode_packet_to_dma(pkt, &s_dma_frames[m * DSHOT_DMA_BUF_LEN]);
    }

    (void)bsp_dshot_dma_start(s_dma_frames, FC_MOTOR_COUNT, DSHOT_DMA_BUF_LEN);
}

void esc_dshot_send_special_cmd(dshot_special_cmd_t cmd, uint8_t repeat_count)
{
    if (!s_initialized) {
        return;
    }

    uint16_t pkt = esc_dshot_build_packet((uint16_t)cmd, true);
    for (uint8_t m = 0U; m < FC_MOTOR_COUNT; m++) {
        encode_packet_to_dma(pkt, &s_dma_frames[m * DSHOT_DMA_BUF_LEN]);
    }

    for (uint8_t r = 0U; r < repeat_count; r++) {
        (void)bsp_dshot_dma_start(s_dma_frames, FC_MOTOR_COUNT, DSHOT_DMA_BUF_LEN);
        bsp_delay_us(1000U);
    }
}
