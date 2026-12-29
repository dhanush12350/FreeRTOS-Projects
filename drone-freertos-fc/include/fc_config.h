#ifndef FC_CONFIG_H
#define FC_CONFIG_H

/* ============================================================================
 * Drone Flight Controller Global Configuration
 * ============================================================================ */

#define FC_FIRMWARE_NAME            "AeroRTOS-FC"
#define FC_FIRMWARE_VERSION_MAJOR   2
#define FC_FIRMWARE_VERSION_MINOR   4
#define FC_FIRMWARE_VERSION_PATCH   0

/* Loop frequencies (Hz) */
#define FC_IMU_LOOP_HZ              1000U
#define FC_RC_LOOP_HZ               250U
#define FC_BARO_NAV_LOOP_HZ         50U
#define FC_FSM_LOOP_HZ              50U
#define FC_TELEMETRY_LOOP_HZ        20U
#define FC_BLACKBOX_LOOP_HZ         100U

#define FC_IMU_DT_SEC               (1.0f / (float)FC_IMU_LOOP_HZ)
#define FC_NAV_DT_SEC               (1.0f / (float)FC_BARO_NAV_LOOP_HZ)
#define FC_FSM_DT_SEC               (1.0f / (float)FC_FSM_LOOP_HZ)

/* FreeRTOS Task Priorities (0 .. configMAX_PRIORITIES - 1) */
#define FC_PRIO_IMU_CONTROL         (7U)
#define FC_PRIO_RC_RECEIVER         (6U)
#define FC_PRIO_BARO_NAV            (5U)
#define FC_PRIO_FSM_SAFETY          (5U)
#define FC_PRIO_BLACKBOX            (3U)
#define FC_PRIO_TELEMETRY           (2U)

/* FreeRTOS Task Stack Sizes (in words, 1 word = 4 bytes on ARM Cortex-M) */
#define FC_STACK_IMU_CONTROL        (1024U)
#define FC_STACK_RC_RECEIVER        (512U)
#define FC_STACK_BARO_NAV           (768U)
#define FC_STACK_FSM_SAFETY         (512U)
#define FC_STACK_TELEMETRY          (640U)
#define FC_STACK_BLACKBOX           (512U)

/* Vehicle Geometry & Motor Limits */
#define FC_MOTOR_COUNT              4U
#define FC_DSHOT_MIN_CMD            48U
#define FC_DSHOT_MAX_CMD            2047U
#define FC_DSHOT_DISARMED_CMD       0U
#define FC_MOTOR_IDLE_THROTTLE      0.06f
#define FC_MOTOR_MAX_THROTTLE       0.98f

/* Attitude & Rate Limits */
#define FC_MAX_TILT_ANGLE_DEG       45.0f
#define FC_MAX_ROLL_RATE_DPS        500.0f
#define FC_MAX_PITCH_RATE_DPS       500.0f
#define FC_MAX_YAW_RATE_DPS         300.0f
#define FC_ARM_MAX_TILT_DEG         20.0f

/* Safety & Failsafe Thresholds */
#define FC_RC_FAILSAFE_TIMEOUT_MS   350U
#define FC_IMU_TIMEOUT_MS           10U
#define FC_GPS_FIX_TIMEOUT_MS       2500U
#define FC_BATT_CELL_COUNT_MAX      6U
#define FC_BATT_CELL_WARN_V         3.50f
#define FC_BATT_CELL_CRIT_V         3.30f
#define FC_BATT_MIN_ARM_V           10.5f

/* RC Deadband & Stick Thresholds */
#define FC_RC_STICK_DEADBAND        0.03f
#define FC_RC_ARM_THROTTLE_MAX      0.05f
#define FC_RC_CHANNEL_COUNT         16U

/* Navigation Limits */
#define FC_NAV_MAX_HORIZ_SPEED_MPS  8.0f
#define FC_NAV_MAX_CLIMB_RATE_MPS   3.0f
#define FC_NAV_RTH_ALTITUDE_M       25.0f
#define FC_NAV_MAX_TILT_DEG         25.0f

/* Watchdog Supervision Bitmask */
#define FC_WDT_BIT_IMU              (1U << 0)
#define FC_WDT_BIT_RC               (1U << 1)
#define FC_WDT_BIT_NAV              (1U << 2)
#define FC_WDT_BIT_TELEM            (1U << 3)
#define FC_WDT_BIT_ALL              (FC_WDT_BIT_IMU | FC_WDT_BIT_RC | FC_WDT_BIT_NAV)

/* Blackbox Ring Buffer */
#define FC_BLACKBOX_RING_CAPACITY   256U

/* Hardware Peripheral Assignments (logical IDs for BSP) */
#define FC_SPI_IMU_BUS              1U
#define FC_I2C_BARO_BUS             1U
#define FC_UART_RC_PORT             1U
#define FC_UART_GPS_PORT            2U
#define FC_UART_TELEM_PORT          3U

#endif /* FC_CONFIG_H */
