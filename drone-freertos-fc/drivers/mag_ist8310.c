#include "mag_ist8310.h"
#include "hal_bsp.h"
#include <math.h>

#define IST8310_REG_WAI         0x00U
#define IST8310_REG_STAT1       0x02U
#define IST8310_REG_DATAXL      0x03U
#define IST8310_REG_CNTL1       0x0AU
#define IST8310_REG_CNTL2       0x0BU
#define IST8310_REG_AVGCNTL     0x41U
#define IST8310_REG_PDCNTL      0x42U

#define IST8310_WAI_VAL         0x10U
#define DEG_TO_RAD              0.017453292519943295f
#define RAD_TO_DEG              57.29577951308232f
#define IST8310_UT_PER_LSB      0.3f

static uint8_t s_i2c_bus = 1U;
static uint8_t s_i2c_addr = IST8310_I2C_ADDR;
static bool s_initialized = false;
static mag_calib_t s_calib = {
    .offset_ut  = { 0.0f, 0.0f, 0.0f },
    .scale      = { 1.0f, 1.0f, 1.0f },
    .calibrated = false
};

static inline int16_t le16_to_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bool mag_ist8310_init(uint8_t i2c_bus, uint8_t i2c_addr)
{
    s_i2c_bus = i2c_bus;
    s_i2c_addr = i2c_addr;
    s_initialized = false;

    uint8_t reset_cmd = 0x01U;
    if (bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_CNTL2, &reset_cmd, 1U) != BSP_OK) {
        return false;
    }
    bsp_delay_us(10000U);

    uint8_t wai = 0U;
    if (bsp_i2c_read_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_WAI, &wai, 1U) != BSP_OK) {
        return false;
    }
    (void)wai;

    /* 16x oversampling average on X/Y/Z, pulse duration normal */
    uint8_t avg_cfg = 0x24U;
    uint8_t pd_cfg  = 0xC0U;
    uint8_t cntl1   = 0x01U; /* Single measurement trigger */

    if (bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_AVGCNTL, &avg_cfg, 1U) != BSP_OK ||
        bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_PDCNTL,  &pd_cfg,  1U) != BSP_OK ||
        bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_CNTL1,   &cntl1,   1U) != BSP_OK) {
        return false;
    }

    s_initialized = true;
    return true;
}

bool mag_ist8310_read(fc_mag_sample_t *out_sample, float roll_deg, float pitch_deg)
{
    if (!s_initialized || out_sample == NULL) {
        return false;
    }

    uint8_t raw[6];
    if (bsp_i2c_read_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_DATAXL, raw, sizeof(raw)) != BSP_OK) {
        out_sample->valid = false;
        return false;
    }

    /* Trigger next single-shot measurement */
    uint8_t trig = 0x01U;
    (void)bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, IST8310_REG_CNTL1, &trig, 1U);

    float mx = ((float)le16_to_i16(&raw[0]) * IST8310_UT_PER_LSB - s_calib.offset_ut.x) * s_calib.scale.x;
    float my = ((float)le16_to_i16(&raw[2]) * IST8310_UT_PER_LSB - s_calib.offset_ut.y) * s_calib.scale.y;
    float mz = ((float)le16_to_i16(&raw[4]) * IST8310_UT_PER_LSB - s_calib.offset_ut.z) * s_calib.scale.z;

    out_sample->timestamp_ms = bsp_millis();
    out_sample->field_ut = (vec3f_t){ mx, my, mz };

    /* Tilt-compensated magnetic heading */
    float r_rad = roll_deg * DEG_TO_RAD;
    float p_rad = pitch_deg * DEG_TO_RAD;
    float cos_r = cosf(r_rad), sin_r = sinf(r_rad);
    float cos_p = cosf(p_rad), sin_p = sinf(p_rad);

    float xh = mx * cos_p + my * sin_r * sin_p + mz * cos_r * sin_p;
    float yh = my * cos_r - mz * sin_r;
    float heading = atan2f(-yh, xh) * RAD_TO_DEG;
    if (heading < 0.0f) {
        heading += 360.0f;
    }

    out_sample->heading_deg = heading;
    out_sample->valid = true;
    return true;
}

void mag_ist8310_set_calib(const mag_calib_t *calib)
{
    if (calib != NULL) {
        s_calib = *calib;
    }
}

void mag_ist8310_get_calib(mag_calib_t *out_calib)
{
    if (out_calib != NULL) {
        *out_calib = s_calib;
    }
}
