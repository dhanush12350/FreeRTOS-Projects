#include "rc_crsf.h"
#include "hal_bsp.h"
#include <math.h>
#include <string.h>

#define CRSF_SYNC_BYTE              0xC8U
#define CRSF_MAX_FRAME_LEN          64U
#define CRSF_FRAMETYPE_RC_CHANNELS  0x16U
#define CRSF_FRAMETYPE_LINK_STATS   0x14U
#define CRSF_RC_PAYLOAD_LEN         22U

/* CRSF 11-bit channel range: 172 (-100%), 992 (0%), 1811 (+100%) */
#define CRSF_CH_MIN                 172.0f
#define CRSF_CH_MID                 992.0f
#define CRSF_CH_MAX                 1811.0f

typedef enum {
    CRSF_STATE_ADDR = 0,
    CRSF_STATE_LEN,
    CRSF_STATE_PAYLOAD
} crsf_state_t;

static uint8_t s_uart_port = 1U;
static crsf_state_t s_state = CRSF_STATE_ADDR;
static uint8_t s_frame_len = 0U;
static uint8_t s_frame_idx = 0U;
static uint8_t s_frame_buf[CRSF_MAX_FRAME_LEN];
static uint16_t s_raw_ch[FC_RC_CHANNEL_COUNT];
static uint32_t s_last_valid_ms = 0U;
static uint8_t s_rssi_pct = 0U;
static uint8_t s_lq_pct = 0U;
static bool s_ever_received = false;

static uint8_t crc8_dvb_s2(const uint8_t *data, size_t len)
{
    uint8_t crc = 0U;
    for (size_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            if (crc & 0x80U) {
                crc = (uint8_t)((crc << 1) ^ 0xD5U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float apply_deadband(float v, float db)
{
    if (fabsf(v) < db) {
        return 0.0f;
    }
    if (v > 0.0f) {
        return (v - db) / (1.0f - db);
    }
    return (v + db) / (1.0f - db);
}

static float norm_bipolar(uint16_t raw)
{
    float v = ((float)raw - CRSF_CH_MID) / (CRSF_CH_MAX - CRSF_CH_MID);
    return apply_deadband(clampf(v, -1.0f, 1.0f), FC_RC_STICK_DEADBAND);
}

static float norm_unipolar(uint16_t raw)
{
    float v = ((float)raw - CRSF_CH_MIN) / (CRSF_CH_MAX - CRSF_CH_MIN);
    return clampf(v, 0.0f, 1.0f);
}

static void unpack_16_channels_11bit(const uint8_t *p)
{
    uint32_t bit_buf = 0U;
    uint8_t bits_in_buf = 0U;
    size_t byte_idx = 0U;

    for (uint8_t ch = 0U; ch < FC_RC_CHANNEL_COUNT; ch++) {
        while (bits_in_buf < 11U) {
            bit_buf |= ((uint32_t)p[byte_idx++]) << bits_in_buf;
            bits_in_buf += 8U;
        }
        s_raw_ch[ch] = (uint16_t)(bit_buf & 0x7FFU);
        bit_buf >>= 11;
        bits_in_buf -= 11U;
    }
}

static bool handle_crsf_frame(uint32_t now_ms)
{
    if (s_frame_len < 3U || s_frame_len > CRSF_MAX_FRAME_LEN) {
        return false;
    }

    uint8_t type = s_frame_buf[0];
    uint8_t crc_rx = s_frame_buf[s_frame_len - 1U];
    uint8_t crc_calc = crc8_dvb_s2(s_frame_buf, (size_t)(s_frame_len - 1U));

    if (crc_rx != crc_calc) {
        return false;
    }

    if (type == CRSF_FRAMETYPE_RC_CHANNELS && (s_frame_len - 2U) == CRSF_RC_PAYLOAD_LEN) {
        unpack_16_channels_11bit(&s_frame_buf[1]);
        s_last_valid_ms = now_ms;
        s_ever_received = true;
        return true;
    }

    if (type == CRSF_FRAMETYPE_LINK_STATS && (s_frame_len - 2U) >= 4U) {
        uint8_t rssi1 = s_frame_buf[1];
        uint8_t lq    = s_frame_buf[3];
        s_rssi_pct = (rssi1 <= 120U) ? (uint8_t)(100U - (rssi1 * 100U) / 120U) : 0U;
        s_lq_pct   = (lq <= 100U) ? lq : 100U;
    }

    return false;
}

static bool parse_crsf_byte(uint8_t byte, uint32_t now_ms)
{
    bool rc_updated = false;

    switch (s_state) {
    case CRSF_STATE_ADDR:
        if (byte == CRSF_SYNC_BYTE || byte == 0xEEU || byte == 0xEAU) {
            s_state = CRSF_STATE_LEN;
        }
        break;

    case CRSF_STATE_LEN:
        if (byte >= 3U && byte <= CRSF_MAX_FRAME_LEN) {
            s_frame_len = byte;
            s_frame_idx = 0U;
            s_state = CRSF_STATE_PAYLOAD;
        } else {
            s_state = CRSF_STATE_ADDR;
        }
        break;

    case CRSF_STATE_PAYLOAD:
        s_frame_buf[s_frame_idx++] = byte;
        if (s_frame_idx >= s_frame_len) {
            rc_updated = handle_crsf_frame(now_ms);
            s_state = CRSF_STATE_ADDR;
        }
        break;

    default:
        s_state = CRSF_STATE_ADDR;
        break;
    }

    return rc_updated;
}

void rc_crsf_init(uint8_t uart_port)
{
    s_uart_port = uart_port;
    s_state = CRSF_STATE_ADDR;
    s_ever_received = false;
    s_last_valid_ms = 0U;
    for (uint8_t i = 0U; i < FC_RC_CHANNEL_COUNT; i++) {
        s_raw_ch[i] = (uint16_t)CRSF_CH_MID;
    }
    s_raw_ch[2] = (uint16_t)CRSF_CH_MIN; /* Throttle low */
}

bool rc_crsf_poll(fc_rc_command_t *out_cmd, uint32_t now_ms)
{
    uint8_t buf[128];
    size_t n = bsp_uart_read_available(s_uart_port, buf, sizeof(buf));
    bool updated = false;

    for (size_t i = 0U; i < n; i++) {
        if (parse_crsf_byte(buf[i], now_ms)) {
            updated = true;
        }
    }

    if (out_cmd == NULL) {
        return updated;
    }

    bool timed_out = (!s_ever_received) || ((now_ms - s_last_valid_ms) > FC_RC_FAILSAFE_TIMEOUT_MS);

    out_cmd->timestamp_ms = now_ms;
    out_cmd->rssi_percent = s_rssi_pct;
    out_cmd->link_quality = s_lq_pct;
    out_cmd->failsafe     = timed_out;
    out_cmd->valid        = !timed_out;

    if (timed_out) {
        out_cmd->roll = 0.0f;
        out_cmd->pitch = 0.0f;
        out_cmd->yaw = 0.0f;
        out_cmd->throttle = 0.0f;
        out_cmd->arm_switch = false;
        out_cmd->requested_mode = FLIGHT_MODE_FAILSAFE_LAND;
        return updated;
    }

    /* Standard AETR channel order: CH1=Roll, CH2=Pitch, CH3=Throttle, CH4=Yaw */
    out_cmd->roll     = norm_bipolar(s_raw_ch[0]);
    out_cmd->pitch    = norm_bipolar(s_raw_ch[1]);
    out_cmd->throttle = norm_unipolar(s_raw_ch[2]);
    out_cmd->yaw      = norm_bipolar(s_raw_ch[3]);

    /* AUX1 (CH5): Arm switch (> 1500us) */
    out_cmd->arm_switch = (s_raw_ch[4] > 1400U);

    /* AUX2 (CH6): 3-position flight mode switch */
    if (s_raw_ch[5] < 700U) {
        out_cmd->requested_mode = FLIGHT_MODE_ACRO;
    } else if (s_raw_ch[5] < 1300U) {
        out_cmd->requested_mode = FLIGHT_MODE_ANGLE;
    } else {
        out_cmd->requested_mode = FLIGHT_MODE_POS_HOLD;
    }

    /* AUX3 (CH7): Return-to-Home */
    out_cmd->rth_switch = (s_raw_ch[6] > 1400U);

    /* AUX4 (CH8): Blackbox trigger */
    out_cmd->blackbox_switch = (s_raw_ch[7] > 1400U);

    return updated;
}
