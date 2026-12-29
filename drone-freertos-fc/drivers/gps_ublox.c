#include "gps_ublox.h"
#include "hal_bsp.h"
#include <string.h>

#define UBX_SYNC1           0xB5U
#define UBX_SYNC2           0x62U
#define UBX_CLASS_NAV       0x01U
#define UBX_ID_NAV_PVT      0x07U
#define UBX_NAV_PVT_LEN     92U
#define UBX_MAX_PAYLOAD     128U

typedef enum {
    UBX_STATE_SYNC1 = 0,
    UBX_STATE_SYNC2,
    UBX_STATE_CLASS,
    UBX_STATE_ID,
    UBX_STATE_LEN1,
    UBX_STATE_LEN2,
    UBX_STATE_PAYLOAD,
    UBX_STATE_CK_A,
    UBX_STATE_CK_B
} ubx_parse_state_t;

static uint8_t s_uart_port = 2U;
static ubx_parse_state_t s_state = UBX_STATE_SYNC1;
static uint8_t  s_msg_class = 0U;
static uint8_t  s_msg_id = 0U;
static uint16_t s_payload_len = 0U;
static uint16_t s_payload_idx = 0U;
static uint8_t  s_ck_a = 0U;
static uint8_t  s_ck_b = 0U;
static uint8_t  s_rx_ck_a = 0U;
static uint8_t  s_payload[UBX_MAX_PAYLOAD];
static fc_gps_sample_t s_latest = { 0 };

static inline int32_t le32_to_i32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

static inline uint16_t le16_to_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void ubx_ck_update(uint8_t byte)
{
    s_ck_a = (uint8_t)(s_ck_a + byte);
    s_ck_b = (uint8_t)(s_ck_b + s_ck_a);
}

static void decode_nav_pvt(const uint8_t *p)
{
    uint8_t fix_type = p[20];
    uint8_t flags    = p[21];
    uint8_t num_sv   = p[23];
    int32_t lon_1e7  = le32_to_i32(&p[24]);
    int32_t lat_1e7  = le32_to_i32(&p[28]);
    int32_t hmsl_mm  = le32_to_i32(&p[36]);
    int32_t vel_n_mm = le32_to_i32(&p[48]);
    int32_t vel_e_mm = le32_to_i32(&p[52]);
    int32_t vel_d_mm = le32_to_i32(&p[56]);
    uint16_t pdop_01 = le16_to_u16(&p[76]);

    s_latest.timestamp_ms  = bsp_millis();
    s_latest.fix_type      = fix_type;
    s_latest.num_sats      = num_sv;
    s_latest.lon_deg       = (double)lon_1e7 * 1e-7;
    s_latest.lat_deg       = (double)lat_1e7 * 1e-7;
    s_latest.alt_msl_m     = (float)hmsl_mm * 0.001f;
    s_latest.vel_north_mps = (float)vel_n_mm * 0.001f;
    s_latest.vel_east_mps  = (float)vel_e_mm * 0.001f;
    s_latest.vel_down_mps  = (float)vel_d_mm * 0.001f;
    s_latest.hdop          = (float)pdop_01 * 0.01f;
    s_latest.valid         = ((flags & 0x01U) != 0U) && (fix_type >= 2U);
}

static bool process_ubx_byte(uint8_t b)
{
    bool new_frame = false;

    switch (s_state) {
    case UBX_STATE_SYNC1:
        if (b == UBX_SYNC1) {
            s_state = UBX_STATE_SYNC2;
        }
        break;

    case UBX_STATE_SYNC2:
        if (b == UBX_SYNC2) {
            s_ck_a = 0U;
            s_ck_b = 0U;
            s_state = UBX_STATE_CLASS;
        } else {
            s_state = UBX_STATE_SYNC1;
        }
        break;

    case UBX_STATE_CLASS:
        s_msg_class = b;
        ubx_ck_update(b);
        s_state = UBX_STATE_ID;
        break;

    case UBX_STATE_ID:
        s_msg_id = b;
        ubx_ck_update(b);
        s_state = UBX_STATE_LEN1;
        break;

    case UBX_STATE_LEN1:
        s_payload_len = b;
        ubx_ck_update(b);
        s_state = UBX_STATE_LEN2;
        break;

    case UBX_STATE_LEN2:
        s_payload_len |= (uint16_t)((uint16_t)b << 8);
        ubx_ck_update(b);
        s_payload_idx = 0U;
        if (s_payload_len == 0U) {
            s_state = UBX_STATE_CK_A;
        } else if (s_payload_len <= UBX_MAX_PAYLOAD) {
            s_state = UBX_STATE_PAYLOAD;
        } else {
            s_state = UBX_STATE_SYNC1;
        }
        break;

    case UBX_STATE_PAYLOAD:
        s_payload[s_payload_idx++] = b;
        ubx_ck_update(b);
        if (s_payload_idx >= s_payload_len) {
            s_state = UBX_STATE_CK_A;
        }
        break;

    case UBX_STATE_CK_A:
        s_rx_ck_a = b;
        s_state = UBX_STATE_CK_B;
        break;

    case UBX_STATE_CK_B:
        if ((s_rx_ck_a == s_ck_a) && (b == s_ck_b)) {
            if (s_msg_class == UBX_CLASS_NAV &&
                s_msg_id == UBX_ID_NAV_PVT &&
                s_payload_len == UBX_NAV_PVT_LEN) {
                decode_nav_pvt(s_payload);
                new_frame = true;
            }
        }
        s_state = UBX_STATE_SYNC1;
        break;

    default:
        s_state = UBX_STATE_SYNC1;
        break;
    }

    return new_frame;
}

void gps_ublox_init(uint8_t uart_port)
{
    s_uart_port = uart_port;
    s_state = UBX_STATE_SYNC1;
    memset(&s_latest, 0, sizeof(s_latest));
}

bool gps_ublox_poll(fc_gps_sample_t *out_sample)
{
    uint8_t rx_buf[128];
    size_t n = bsp_uart_read_available(s_uart_port, rx_buf, sizeof(rx_buf));
    bool updated = false;

    for (size_t i = 0U; i < n; i++) {
        if (process_ubx_byte(rx_buf[i])) {
            updated = true;
        }
    }

    if (out_sample != NULL) {
        *out_sample = s_latest;
    }
    return updated;
}

bool gps_ublox_has_3d_fix(const fc_gps_sample_t *sample)
{
    if (sample == NULL) {
        return false;
    }
    return sample->valid && (sample->fix_type >= 3U) && (sample->num_sats >= 6U);
}
