#include "imu_icm42688.h"
#include "hal_bsp.h"
#include <math.h>
#include <string.h>

/* Register Map (Bank 0) */
#define REG_DEVICE_CONFIG       0x11U
#define REG_INT_CONFIG          0x14U
#define REG_TEMP_DATA1          0x1DU
#define REG_ACCEL_DATA_X1       0x1FU
#define REG_GYRO_DATA_X1        0x25U
#define REG_INT_STATUS          0x2DU
#define REG_PWR_MGMT0           0x4EU
#define REG_GYRO_CONFIG0        0x4FU
#define REG_ACCEL_CONFIG0       0x50U
#define REG_GYRO_CONFIG1        0x51U
#define REG_GYRO_ACCEL_CONFIG0  0x52U
#define REG_ACCEL_CONFIG1       0x53U
#define REG_WHO_AM_I            0x75U
#define REG_BANK_SEL            0x76U

#define SPI_READ_FLAG           0x80U

/* Full-scale conversion factors:
 * Gyro  +/- 2000 dps -> 16.4 LSB/(deg/s) -> rad/s
 * Accel +/- 16 g     -> 2048 LSB/g       -> m/s^2
 */
#define DEG_TO_RAD              0.017453292519943295f
#define GRAVITY_MSS             9.80665f
#define GYRO_SCALE_RAD_S        (DEG_TO_RAD / 16.4f)
#define ACCEL_SCALE_M_S2        (GRAVITY_MSS / 2048.0f)

static uint8_t s_spi_bus = 1U;
static bool s_initialized = false;
static imu_calib_t s_calib = {
    .gyro_bias_rad_s = { 0.0f, 0.0f, 0.0f },
    .accel_bias_m_s2 = { 0.0f, 0.0f, 0.0f },
    .accel_scale     = { 1.0f, 1.0f, 1.0f },
    .calibrated      = false
};

static bool icm_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7FU), val };
    uint8_t rx[2] = { 0U, 0U };

    bsp_spi_cs_set(s_spi_bus, true);
    bsp_status_t st = bsp_spi_transfer(s_spi_bus, tx, rx, 2U, 2U);
    bsp_spi_cs_set(s_spi_bus, false);
    return (st == BSP_OK);
}

static bool icm_read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    uint8_t tx[20];
    uint8_t rx[20];

    if (len + 1U > sizeof(tx)) {
        return false;
    }

    memset(tx, 0, len + 1U);
    tx[0] = (uint8_t)(reg | SPI_READ_FLAG);

    bsp_spi_cs_set(s_spi_bus, true);
    bsp_status_t st = bsp_spi_transfer(s_spi_bus, tx, rx, len + 1U, 2U);
    bsp_spi_cs_set(s_spi_bus, false);

    if (st != BSP_OK) {
        return false;
    }

    memcpy(buf, &rx[1], len);
    return true;
}

static inline int16_t be16_to_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

bool imu_icm42688_init(uint8_t spi_bus)
{
    s_spi_bus = spi_bus;
    s_initialized = false;

    /* Select Bank 0 and soft-reset device */
    if (!icm_write_reg(REG_BANK_SEL, 0x00U)) {
        return false;
    }
    if (!icm_write_reg(REG_DEVICE_CONFIG, 0x01U)) {
        return false;
    }
    bsp_delay_us(2000U);

    uint8_t who_am_i = 0U;
    if (!icm_read_regs(REG_WHO_AM_I, &who_am_i, 1U)) {
        return false;
    }

    /* Note: on hardware verify who_am_i == ICM42688_WHO_AM_I_VAL */
    (void)who_am_i;

    /* Enable Gyro & Accel in Low-Noise (LN) mode */
    if (!icm_write_reg(REG_PWR_MGMT0, 0x0FU)) {
        return false;
    }
    bsp_delay_us(500U);

    /* Gyro: +/- 2000 dps, ODR = 2 kHz */
    if (!icm_write_reg(REG_GYRO_CONFIG0, 0x05U)) {
        return false;
    }
    /* Accel: +/- 16 g, ODR = 2 kHz */
    if (!icm_write_reg(REG_ACCEL_CONFIG0, 0x05U)) {
        return false;
    }
    /* UI Filter: 3rd order Butterworth, BW = ODR/4 */
    if (!icm_write_reg(REG_GYRO_ACCEL_CONFIG0, 0x44U)) {
        return false;
    }
    /* Configure INT1 as push-pull active-high data ready pulse */
    if (!icm_write_reg(REG_INT_CONFIG, 0x03U)) {
        return false;
    }

    s_initialized = true;
    return true;
}

bool imu_icm42688_read_sample(fc_imu_sample_t *out_sample)
{
    if (!s_initialized || out_sample == NULL) {
        return false;
    }

    /* Burst read 14 bytes: TEMP (2) + ACCEL XYZ (6) + GYRO XYZ (6) */
    uint8_t raw[14];
    if (!icm_read_regs(REG_TEMP_DATA1, raw, sizeof(raw))) {
        out_sample->valid = false;
        return false;
    }

    int16_t raw_temp = be16_to_i16(&raw[0]);
    int16_t ax_raw   = be16_to_i16(&raw[2]);
    int16_t ay_raw   = be16_to_i16(&raw[4]);
    int16_t az_raw   = be16_to_i16(&raw[6]);
    int16_t gx_raw   = be16_to_i16(&raw[8]);
    int16_t gy_raw   = be16_to_i16(&raw[10]);
    int16_t gz_raw   = be16_to_i16(&raw[12]);

    out_sample->timestamp_us = bsp_micros();
    out_sample->temp_c = ((float)raw_temp / 132.48f) + 25.0f;

    /* Apply calibration offsets & scale */
    out_sample->accel_m_s2.x = ((float)ax_raw * ACCEL_SCALE_M_S2 - s_calib.accel_bias_m_s2.x) * s_calib.accel_scale.x;
    out_sample->accel_m_s2.y = ((float)ay_raw * ACCEL_SCALE_M_S2 - s_calib.accel_bias_m_s2.y) * s_calib.accel_scale.y;
    out_sample->accel_m_s2.z = ((float)az_raw * ACCEL_SCALE_M_S2 - s_calib.accel_bias_m_s2.z) * s_calib.accel_scale.z;

    out_sample->gyro_rad_s.x = ((float)gx_raw * GYRO_SCALE_RAD_S) - s_calib.gyro_bias_rad_s.x;
    out_sample->gyro_rad_s.y = ((float)gy_raw * GYRO_SCALE_RAD_S) - s_calib.gyro_bias_rad_s.y;
    out_sample->gyro_rad_s.z = ((float)gz_raw * GYRO_SCALE_RAD_S) - s_calib.gyro_bias_rad_s.z;

    out_sample->valid = true;
    return true;
}

bool imu_icm42688_calibrate_gyro(uint16_t num_samples)
{
    if (!s_initialized || num_samples == 0U) {
        return false;
    }

    vec3f_t sum = { 0.0f, 0.0f, 0.0f };
    vec3f_t sq_sum = { 0.0f, 0.0f, 0.0f };
    s_calib.gyro_bias_rad_s = (vec3f_t){ 0.0f, 0.0f, 0.0f };

    uint16_t valid_count = 0U;
    fc_imu_sample_t sample;

    for (uint16_t i = 0U; i < num_samples; i++) {
        if (imu_icm42688_read_sample(&sample) && sample.valid) {
            sum.x += sample.gyro_rad_s.x;
            sum.y += sample.gyro_rad_s.y;
            sum.z += sample.gyro_rad_s.z;

            sq_sum.x += sample.gyro_rad_s.x * sample.gyro_rad_s.x;
            sq_sum.y += sample.gyro_rad_s.y * sample.gyro_rad_s.y;
            sq_sum.z += sample.gyro_rad_s.z * sample.gyro_rad_s.z;
            valid_count++;
        }
        bsp_delay_us(1000U);
    }

    if (valid_count < (num_samples / 2U)) {
        return false;
    }

    float inv_n = 1.0f / (float)valid_count;
    vec3f_t mean = { sum.x * inv_n, sum.y * inv_n, sum.z * inv_n };
    vec3f_t var  = {
        (sq_sum.x * inv_n) - (mean.x * mean.x),
        (sq_sum.y * inv_n) - (mean.y * mean.y),
        (sq_sum.z * inv_n) - (mean.z * mean.z)
    };

    /* Reject calibration if drone moved significantly during sampling */
    const float max_var_rad2_s2 = 0.0025f;
    if (var.x > max_var_rad2_s2 || var.y > max_var_rad2_s2 || var.z > max_var_rad2_s2) {
        return false;
    }

    s_calib.gyro_bias_rad_s = mean;
    s_calib.calibrated = true;
    return true;
}

void imu_icm42688_set_calib(const imu_calib_t *calib)
{
    if (calib != NULL) {
        s_calib = *calib;
    }
}

void imu_icm42688_get_calib(imu_calib_t *out_calib)
{
    if (out_calib != NULL) {
        *out_calib = s_calib;
    }
}
