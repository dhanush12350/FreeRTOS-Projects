#include "flight_fsm.h"
#include "hal_bsp.h"
#include <math.h>
#include <string.h>

static fc_system_status_t s_status;
static float s_vbat_lpf = 16.0f;
static float s_curr_lpf = 0.0f;
static uint32_t s_prearm_start_ms = 0U;
static bool s_prev_arm_sw = false;

static uint8_t detect_cell_count(float vbat_v)
{
    if (vbat_v < 5.0f)  return 1U;
    if (vbat_v < 9.0f)  return 2U;
    if (vbat_v < 13.2f) return 3U;
    if (vbat_v < 17.5f) return 4U;
    if (vbat_v < 21.8f) return 5U;
    return 6U;
}

static void update_battery_monitor(float dt_sec)
{
    float vbat = bsp_adc_read_vbat_v();
    float curr = bsp_adc_read_current_a();

    s_vbat_lpf += 0.1f * (vbat - s_vbat_lpf);
    s_curr_lpf += 0.2f * (curr - s_curr_lpf);

    if (s_status.battery.cell_count == 0U && s_vbat_lpf > 6.0f) {
        s_status.battery.cell_count = detect_cell_count(s_vbat_lpf);
    }

    uint8_t cells = (s_status.battery.cell_count > 0U) ? s_status.battery.cell_count : 4U;
    float cell_v = s_vbat_lpf / (float)cells;

    s_status.battery.voltage_v      = s_vbat_lpf;
    s_status.battery.current_a      = s_curr_lpf;
    s_status.battery.mah_drawn     += (s_curr_lpf * 1000.0f) * (dt_sec / 3600.0f);
    s_status.battery.cell_voltage_v = cell_v;
    s_status.battery.low_warn       = (cell_v < FC_BATT_CELL_WARN_V);
    s_status.battery.crit_warn      = (cell_v < FC_BATT_CELL_CRIT_V);

    if (s_status.battery.low_warn) {
        s_status.fault_mask |= FAULT_BATT_LOW;
    } else {
        s_status.fault_mask &= ~FAULT_BATT_LOW;
    }

    if (s_status.battery.crit_warn) {
        s_status.fault_mask |= FAULT_BATT_CRITICAL;
    } else {
        s_status.fault_mask &= ~FAULT_BATT_CRITICAL;
    }
}

static bool run_prearm_checks(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    bool imu_ok,
    bool baro_ok)
{
    if (!imu_ok) {
        s_status.fault_mask |= FAULT_IMU_COMM;
        return false;
    }
    if (!baro_ok) {
        s_status.fault_mask |= FAULT_BARO_COMM;
    }
    if (rc == NULL || !rc->valid || rc->failsafe) {
        s_status.fault_mask |= FAULT_RC_FAILSAFE;
        return false;
    }
    if (rc->throttle > FC_RC_ARM_THROTTLE_MAX) {
        return false;
    }
    if (att == NULL ||
        fabsf(att->roll_deg)  > FC_ARM_MAX_TILT_DEG ||
        fabsf(att->pitch_deg) > FC_ARM_MAX_TILT_DEG) {
        s_status.fault_mask |= FAULT_TILT_EXCESSIVE;
        return false;
    }
    if (s_status.battery.voltage_v < FC_BATT_MIN_ARM_V) {
        s_status.fault_mask |= FAULT_BATT_LOW;
        return false;
    }

    s_status.fault_mask &= ~(FAULT_TILT_EXCESSIVE | FAULT_RC_FAILSAFE | FAULT_IMU_COMM);
    return true;
}

void flight_fsm_init(void)
{
    memset(&s_status, 0, sizeof(s_status));
    s_status.arm_state   = ARM_STATE_DISARMED;
    s_status.flight_mode = FLIGHT_MODE_DISARMED;
    s_vbat_lpf = bsp_adc_read_vbat_v();
    s_status.battery.cell_count = detect_cell_count(s_vbat_lpf);
    s_prev_arm_sw = false;
}

void flight_fsm_set_fault(fc_fault_flags_t fault)
{
    s_status.fault_mask |= (uint32_t)fault;
}

void flight_fsm_clear_fault(fc_fault_flags_t fault)
{
    s_status.fault_mask &= ~((uint32_t)fault);
}

void flight_fsm_update(
    const fc_rc_command_t *rc,
    const fc_attitude_state_t *att,
    const fc_gps_sample_t *gps,
    bool imu_ok,
    bool baro_ok,
    float dt_sec,
    uint32_t now_ms,
    fc_system_status_t *out_status)
{
    s_status.uptime_ms = now_ms;
    update_battery_monitor(dt_sec);

    if (!imu_ok) {
        s_status.fault_mask |= FAULT_IMU_COMM;
    } else {
        s_status.fault_mask &= ~FAULT_IMU_COMM;
    }

    bool arm_sw = (rc != NULL && rc->valid && rc->arm_switch);
    bool arm_rising = arm_sw && !s_prev_arm_sw;
    s_prev_arm_sw = arm_sw;

    switch (s_status.arm_state) {
    case ARM_STATE_DISARMED:
        s_status.flight_mode = FLIGHT_MODE_DISARMED;
        bsp_led_set(BSP_LED_ARMED, false);

        if (arm_rising) {
            s_prearm_start_ms = now_ms;
            s_status.arm_state = ARM_STATE_PREARM_CHECK;
        }
        break;

    case ARM_STATE_PREARM_CHECK:
        if (!arm_sw) {
            s_status.arm_state = ARM_STATE_DISARMED;
        } else if (run_prearm_checks(rc, att, imu_ok, baro_ok)) {
            if ((now_ms - s_prearm_start_ms) >= 150U) {
                s_status.arm_state = ARM_STATE_ARMED;
                if (gps != NULL && gps->valid && gps->fix_type >= 3U && !s_status.home_set) {
                    s_status.home_set     = true;
                    s_status.home_lat_deg = gps->lat_deg;
                    s_status.home_lon_deg = gps->lon_deg;
                    s_status.home_alt_m   = gps->alt_msl_m;
                }
            }
        } else {
            s_status.arm_state = ARM_STATE_DISARMED;
        }
        break;

    case ARM_STATE_ARMED:
        bsp_led_set(BSP_LED_ARMED, true);

        if (!imu_ok) {
            s_status.arm_state   = ARM_STATE_EMERGENCY_STOP;
            s_status.flight_mode = FLIGHT_MODE_DISARMED;
            break;
        }

        if (rc == NULL || rc->failsafe || !rc->valid) {
            s_status.fault_mask |= FAULT_RC_FAILSAFE;
            s_status.flight_mode = FLIGHT_MODE_FAILSAFE_LAND;
        } else if (!arm_sw) {
            s_status.arm_state   = ARM_STATE_DISARMED;
            s_status.flight_mode = FLIGHT_MODE_DISARMED;
        } else {
            s_status.fault_mask &= ~FAULT_RC_FAILSAFE;
            if (rc->rth_switch && s_status.home_set && gps != NULL && gps->valid && gps->fix_type >= 3U) {
                s_status.flight_mode = FLIGHT_MODE_RTH;
            } else if (rc->requested_mode == FLIGHT_MODE_POS_HOLD && (gps == NULL || !gps->valid || gps->fix_type < 3U)) {
                /* Graceful fallback to AltHold if GPS fix is lost */
                s_status.flight_mode = FLIGHT_MODE_ALT_HOLD;
            } else {
                s_status.flight_mode = rc->requested_mode;
            }
        }
        break;

    case ARM_STATE_EMERGENCY_STOP:
        s_status.flight_mode = FLIGHT_MODE_DISARMED;
        bsp_led_set(BSP_LED_ARMED, false);
        bsp_led_set(BSP_LED_ERROR, true);
        if (!arm_sw && imu_ok) {
            s_status.arm_state = ARM_STATE_DISARMED;
            bsp_led_set(BSP_LED_ERROR, false);
        }
        break;

    default:
        s_status.arm_state = ARM_STATE_DISARMED;
        break;
    }

    if (out_status != NULL) {
        *out_status = s_status;
    }
}
