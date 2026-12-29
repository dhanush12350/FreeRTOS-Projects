#ifndef BARO_BMP388_H
#define BARO_BMP388_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * BMP388 I2C Barometric Pressure & Altitude Driver
 * ============================================================================ */

#define BMP388_I2C_ADDR_PRIMARY     0x76U
#define BMP388_I2C_ADDR_SECONDARY   0x77U

bool baro_bmp388_init(uint8_t i2c_bus, uint8_t i2c_addr);
bool baro_bmp388_update(fc_baro_sample_t *out_sample, float dt_sec);
void baro_bmp388_set_ground_pressure(float pressure_pa);

#endif /* BARO_BMP388_H */
