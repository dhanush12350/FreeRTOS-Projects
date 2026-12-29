#include "telemetry_mavlink.h"
#include "hal_bsp.h"
#include <string.h>

#define MAVLINK_STX_V1          0xFEU
#define MAVLINK_SYS_ID          1U
#define MAVLINK_COMP_ID         1U

#define MAV_MSG_HEARTBEAT       0U
#define MAV_MSG_SYS_STATUS      1U
#define MAV_MSG_ATTITUDE        30U
#define MAV_MSG_GLOBAL_POS_INT  33U

#define DEG_TO_RAD              0.017453292519943295f

static uint8_t s_uart_port = 3U;
static uint8_t s_seq = 0U;

static uint16_t crc_accumulate(uint8_t data, uint16_t crc)
{
    uint8_t tmp = (uint8_t)(data ^ (uint8_t)(crc & 0xFFU));
    tmp ^= (uint8_t)(tmp << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ (tmp >> 4));
}

static uint16_t crc_calculate(const uint8_t *buf, size_t len, uint8_t crc_extra)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc = crc_accumulate(buf[i], crc);
    }
    crc = crc_accumulate(crc_extra, crc);
    return crc;
}

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void put_f32_le(uint8_t *p, float v)
{
    uint32_t u = 0U;
    memcpy(&u, &v, sizeof(u));
    put_u32_le(p, u);
}

static void send_mavlink_frame(uint8_t msg_id, uint8_t crc_extra, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[72];
    if ((size_t)len + 8U > sizeof(frame)) {
        return;
    }

    frame[0] = MAVLINK_STX_V1;
    frame[1] = len;
    frame[2] = s_seq++;
    frame[3] = MAVLINK_SYS_ID;
    frame[4] = MAVLINK_COMP_ID;
    frame[5] = msg_id;
    memcpy(&frame[6], payload, len);

    uint16_t crc = crc_calculate(&frame[1], (size_t)(len + 5U), crc_extra);
    frame[6U + len] = (uint8_t)(crc & 0xFFU);
    frame[7U + len] = (uint8_t)((crc >> 8) & 0xFFU);

    (void)bsp_uart_write(s_uart_port, frame, (size_t)(len + 8U));
}

void telemetry_mavlink_init(uint8_t uart_port)
{
    s_uart_port = uart_port;
    s_seq = 0U;
}

void telemetry_mavlink_send_heartbeat(const fc_system_status_t *sys)
{
    if (sys == NULL) {
        return;
    }

    uint8_t payload[9];
    memset(payload, 0, sizeof(payload));

    put_u32_le(&payload[0], (uint32_t)sys->flight_mode);
    payload[4] = 2U; /* MAV_TYPE_QUADROTOR */
    payload[5] = 12U; /* MAV_AUTOPILOT_PX4 / generic */
    payload[6] = (sys->arm_state == ARM_STATE_ARMED) ? 0x80U : 0x00U;
    payload[7] = (sys->arm_state == ARM_STATE_ARMED) ? 4U : 3U; /* ACTIVE vs STANDBY */
    payload[8] = 3U; /* MAVLink version */

    send_mavlink_frame(MAV_MSG_HEARTBEAT, 50U, payload, sizeof(payload));
}

void telemetry_mavlink_send_attitude(const fc_attitude_state_t *att, uint32_t boot_ms)
{
    if (att == NULL) {
        return;
    }

    uint8_t payload[28];
    put_u32_le(&payload[0], boot_ms);
    put_f32_le(&payload[4],  att->roll_deg * DEG_TO_RAD);
    put_f32_le(&payload[8],  att->pitch_deg * DEG_TO_RAD);
    put_f32_le(&payload[12], att->yaw_deg * DEG_TO_RAD);
    put_f32_le(&payload[16], att->rates_dps.x * DEG_TO_RAD);
    put_f32_le(&payload[20], att->rates_dps.y * DEG_TO_RAD);
    put_f32_le(&payload[24], att->rates_dps.z * DEG_TO_RAD);

    send_mavlink_frame(MAV_MSG_ATTITUDE, 39U, payload, sizeof(payload));
}

void telemetry_mavlink_send_sys_status(const fc_system_status_t *sys)
{
    if (sys == NULL) {
        return;
    }

    uint8_t payload[31];
    memset(payload, 0, sizeof(payload));

    uint16_t mv = (uint16_t)(sys->battery.voltage_v * 1000.0f);
    int16_t  ca = (int16_t)(sys->battery.current_a * 100.0f);
    uint16_t load = (uint16_t)sys->cpu_load_pct * 10U;

    put_u32_le(&payload[0],  0x0FU);
    put_u32_le(&payload[4],  0x0FU);
    put_u32_le(&payload[8],  ~sys->fault_mask);
    put_u16_le(&payload[12], load);
    put_u16_le(&payload[14], mv);
    put_u16_le(&payload[16], (uint16_t)ca);
    payload[30] = 100U;

    send_mavlink_frame(MAV_MSG_SYS_STATUS, 124U, payload, sizeof(payload));
}

void telemetry_mavlink_send_gps(const fc_gps_sample_t *gps, uint32_t boot_ms)
{
    if (gps == NULL || !gps->valid) {
        return;
    }

    uint8_t payload[28];
    int32_t lat_e7 = (int32_t)(gps->lat_deg * 1e7);
    int32_t lon_e7 = (int32_t)(gps->lon_deg * 1e7);
    int32_t alt_mm = (int32_t)(gps->alt_msl_m * 1000.0f);
    int16_t vx_cms = (int16_t)(gps->vel_north_mps * 100.0f);
    int16_t vy_cms = (int16_t)(gps->vel_east_mps * 100.0f);
    int16_t vz_cms = (int16_t)(gps->vel_down_mps * 100.0f);

    put_u32_le(&payload[0],  boot_ms);
    put_u32_le(&payload[4],  (uint32_t)lat_e7);
    put_u32_le(&payload[8],  (uint32_t)lon_e7);
    put_u32_le(&payload[12], (uint32_t)alt_mm);
    put_u32_le(&payload[16], (uint32_t)alt_mm);
    put_u16_le(&payload[20], (uint16_t)vx_cms);
    put_u16_le(&payload[22], (uint16_t)vy_cms);
    put_u16_le(&payload[24], (uint16_t)vz_cms);
    put_u16_le(&payload[26], 0xFFFFU);

    send_mavlink_frame(MAV_MSG_GLOBAL_POS_INT, 104U, payload, sizeof(payload));
}
