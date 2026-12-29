#include "baro_bmp388.h"
#include "hal_bsp.h"
#include <math.h>
#include <string.h>

#define BMP388_REG_CHIP_ID      0x00U
#define BMP388_REG_ERR_REG      0x02U
#define BMP388_REG_STATUS       0x03U
#define BMP388_REG_DATA_0       0x04U
#define BMP388_REG_PWR_CTRL     0x1BU
#define BMP388_REG_OSR          0x1CU
#define BMP388_REG_ODR          0x1DU
#define BMP388_REG_CONFIG       0x1FU
#define BMP388_REG_CALIB_DATA   0x31U
#define BMP388_REG_CMD          0x7EU

#define BMP388_CHIP_ID_VAL      0x50U
#define BMP388_SOFT_RESET_CMD   0xB6U

typedef struct {
    float par_t1, par_t2, par_t3;
    float par_p1, par_p2, par_p3, par_p4;
    float par_p5, par_p6, par_p7, par_p8;
    float par_p9, par_p10, par_p11;
    float t_lin;
} bmp388_calib_t;

static uint8_t s_i2c_bus = 1U;
static uint8_t s_i2c_addr = BMP388_I2C_ADDR_PRIMARY;
static bool s_initialized = false;
static bmp388_calib_t s_calib;
static float s_ground_pressure_pa = 101325.0f;
static float s_prev_alt_m = 0.0f;
static float s_vel_lpf_mps = 0.0f;
static bool s_first_sample = true;

static void parse_calib_coeffs(const uint8_t *raw)
{
    uint16_t t1 = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
    uint16_t t2 = (uint16_t)raw[2] | ((uint16_t)raw[3] << 8);
    int8_t   t3 = (int8_t)raw[4];

    int16_t  p1 = (int16_t)((uint16_t)raw[5] | ((uint16_t)raw[6] << 8));
    int16_t  p2 = (int16_t)((uint16_t)raw[7] | ((uint16_t)raw[8] << 8));
    int8_t   p3 = (int8_t)raw[9];
    int8_t   p4 = (int8_t)raw[10];
    uint16_t p5 = (uint16_t)raw[11] | ((uint16_t)raw[12] << 8);
    uint16_t p6 = (uint16_t)raw[13] | ((uint16_t)raw[14] << 8);
    int8_t   p7 = (int8_t)raw[15];
    int8_t   p8 = (int8_t)raw[16];
    int16_t  p9 = (int16_t)((uint16_t)raw[17] | ((uint16_t)raw[18] << 8));
    int8_t   p10 = (int8_t)raw[19];
    int8_t   p11 = (int8_t)raw[20];

    s_calib.par_t1 = (float)t1 / 0.00390625f;
    s_calib.par_t2 = (float)t2 / 1073741824.0f;
    s_calib.par_t3 = (float)t3 / 281474976710656.0f;

    s_calib.par_p1  = ((float)p1 - 16384.0f) / 1048576.0f;
    s_calib.par_p2  = ((float)p2 - 16384.0f) / 536870912.0f;
    s_calib.par_p3  = (float)p3 / 4294967296.0f;
    s_calib.par_p4  = (float)p4 / 137438953472.0f;
    s_calib.par_p5  = (float)p5 / 0.125f;
    s_calib.par_p6  = (float)p6 / 64.0f;
    s_calib.par_p7  = (float)p7 / 256.0f;
    s_calib.par_p8  = (float)p8 / 32768.0f;
    s_calib.par_p9  = (float)p9 / 281474976710656.0f;
    s_calib.par_p10 = (float)p10 / 281474976710656.0f;
    s_calib.par_p11 = (float)p11 / 36893488147419103232.0f;
}

static float compensate_temperature(uint32_t uncomp_temp)
{
    float partial1 = (float)uncomp_temp - s_calib.par_t1;
    float partial2 = partial1 * s_calib.par_t2;
    s_calib.t_lin = partial2 + (partial1 * partial1) * s_calib.par_t3;
    return s_calib.t_lin;
}

static float compensate_pressure(uint32_t uncomp_press)
{
    float t = s_calib.t_lin;
    float t2 = t * t;
    float t3 = t2 * t;

    float partial1 = s_calib.par_p6 * t;
    float partial2 = s_calib.par_p7 * t2;
    float partial3 = s_calib.par_p8 * t3;
    float out1 = s_calib.par_p5 + partial1 + partial2 + partial3;

    partial1 = s_calib.par_p2 * t;
    partial2 = s_calib.par_p3 * t2;
    partial3 = s_calib.par_p4 * t3;
    float out2 = (float)uncomp_press * (s_calib.par_p1 + partial1 + partial2 + partial3);

    float p_sq = (float)uncomp_press * (float)uncomp_press;
    float partial4 = s_calib.par_p9 + s_calib.par_p10 * t;
    float out3 = p_sq * partial4 + (p_sq * (float)uncomp_press) * s_calib.par_p11;

    return out1 + out2 + out3;
}

bool baro_bmp388_init(uint8_t i2c_bus, uint8_t i2c_addr)
{
    s_i2c_bus = i2c_bus;
    s_i2c_addr = i2c_addr;
    s_initialized = false;
    s_first_sample = true;

    uint8_t reset_cmd = BMP388_SOFT_RESET_CMD;
    if (bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_CMD, &reset_cmd, 1U) != BSP_OK) {
        return false;
    }
    bsp_delay_us(2000U);

    uint8_t chip_id = 0U;
    if (bsp_i2c_read_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_CHIP_ID, &chip_id, 1U) != BSP_OK) {
        return false;
    }
    (void)chip_id;

    uint8_t calib_raw[21];
    if (bsp_i2c_read_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_CALIB_DATA, calib_raw, sizeof(calib_raw)) != BSP_OK) {
        return false;
    }
    parse_calib_coeffs(calib_raw);

    /* OSR: x8 pressure, x2 temperature; ODR: 50 Hz; IIR coeff = 3 */
    uint8_t osr_cfg = 0x0BU;
    uint8_t odr_cfg = 0x02U;
    uint8_t iir_cfg = 0x04U;
    uint8_t pwr_cfg = 0x33U; /* Normal mode + press_en + temp_en */

    if (bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_OSR, &osr_cfg, 1U) != BSP_OK ||
        bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_ODR, &odr_cfg, 1U) != BSP_OK ||
        bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_CONFIG, &iir_cfg, 1U) != BSP_OK ||
        bsp_i2c_write_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_PWR_CTRL, &pwr_cfg, 1U) != BSP_OK) {
        return false;
    }

    s_initialized = true;
    return true;
}

void baro_bmp388_set_ground_pressure(float pressure_pa)
{
    if (pressure_pa > 30000.0f && pressure_pa < 120000.0f) {
        s_ground_pressure_pa = pressure_pa;
    }
}

bool baro_bmp388_update(fc_baro_sample_t *out_sample, float dt_sec)
{
    if (!s_initialized || out_sample == NULL || dt_sec <= 0.0f) {
        return false;
    }

    uint8_t raw[6];
    if (bsp_i2c_read_reg(s_i2c_bus, s_i2c_addr, BMP388_REG_DATA_0, raw, sizeof(raw)) != BSP_OK) {
        out_sample->valid = false;
        return false;
    }

    uint32_t uncomp_press = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) | ((uint32_t)raw[2] << 16);
    uint32_t uncomp_temp  = (uint32_t)raw[3] | ((uint32_t)raw[4] << 8) | ((uint32_t)raw[5] << 16);

    float temp_c = compensate_temperature(uncomp_temp);
    float press_pa = compensate_pressure(uncomp_press);
    if (press_pa < 10000.0f) {
        press_pa = s_ground_pressure_pa;
    }

    /* Hypsometric barometric altitude formula */
    float alt_m = 44330.0f * (1.0f - powf(press_pa / s_ground_pressure_pa, 0.19029495f));

    if (s_first_sample) {
        s_prev_alt_m = alt_m;
        s_vel_lpf_mps = 0.0f;
        s_first_sample = false;
    } else {
        float raw_vel = (alt_m - s_prev_alt_m) / dt_sec;
        s_vel_lpf_mps = s_vel_lpf_mps + 0.2f * (raw_vel - s_vel_lpf_mps);
        s_prev_alt_m = alt_m;
    }

    out_sample->timestamp_ms = bsp_millis();
    out_sample->temperature_c = temp_c;
    out_sample->pressure_pa = press_pa;
    out_sample->altitude_m = alt_m;
    out_sample->vert_vel_mps = s_vel_lpf_mps;
    out_sample->valid = true;
    return true;
}
