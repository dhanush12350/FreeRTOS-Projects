#ifndef MAG_IST8310_H
#define MAG_IST8310_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_types.h"

/* ============================================================================
 * IST8310 3-Axis I2C Magnetometer Driver with Hard-Iron Calibration
 * ============================================================================ */

#define IST8310_I2C_ADDR    0x0EU

typedef struct {
    uint32_t timestamp_ms;
    vec3f_t  field_ut;
    float    heading_deg;
    bool     valid;
} fc_mag_sample_t;

typedef struct {
    vec3f_t offset_ut;
    vec3f_t scale;
    bool    calibrated;
} mag_calib_t;

bool mag_ist8310_init(uint8_t i2c_bus, uint8_t i2c_addr);
bool mag_ist8310_read(fc_mag_sample_t *out_sample, float roll_deg, float pitch_deg);
void mag_ist8310_set_calib(const mag_calib_t *calib);
void mag_ist8310_get_calib(mag_calib_t *out_calib);

#endif /* MAG_IST8310_H */
