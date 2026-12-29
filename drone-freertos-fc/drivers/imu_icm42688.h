#ifndef IMU_ICM42688_H
#define IMU_ICM42688_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * ICM-42688-P 6-Axis High-Precision SPI IMU Driver
 * ============================================================================ */

#define ICM42688_WHO_AM_I_VAL       0x47U

typedef struct {
    vec3f_t gyro_bias_rad_s;
    vec3f_t accel_bias_m_s2;
    vec3f_t accel_scale;
    bool    calibrated;
} imu_calib_t;

bool imu_icm42688_init(uint8_t spi_bus);
bool imu_icm42688_read_sample(fc_imu_sample_t *out_sample);
bool imu_icm42688_calibrate_gyro(uint16_t num_samples);
void imu_icm42688_set_calib(const imu_calib_t *calib);
void imu_icm42688_get_calib(imu_calib_t *out_calib);

#endif /* IMU_ICM42688_H */
