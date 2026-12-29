#ifndef FC_TYPES_H
#define FC_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include "fc_config.h"

/* ============================================================================
 * Shared Data Structures for Drone Flight Controller
 * ============================================================================ */

typedef enum {
    FLIGHT_MODE_DISARMED = 0,
    FLIGHT_MODE_ACRO,
    FLIGHT_MODE_ANGLE,
    FLIGHT_MODE_ALT_HOLD,
    FLIGHT_MODE_POS_HOLD,
    FLIGHT_MODE_RTH,
    FLIGHT_MODE_FAILSAFE_LAND
} fc_flight_mode_t;

typedef enum {
    ARM_STATE_DISARMED = 0,
    ARM_STATE_PREARM_CHECK,
    ARM_STATE_ARMED,
    ARM_STATE_EMERGENCY_STOP
} fc_arm_state_t;

typedef enum {
    FAULT_NONE              = 0x0000U,
    FAULT_IMU_COMM          = 0x0001U,
    FAULT_IMU_CALIB         = 0x0002U,
    FAULT_RC_FAILSAFE       = 0x0004U,
    FAULT_BARO_COMM         = 0x0008U,
    FAULT_GPS_NO_FIX        = 0x0010U,
    FAULT_BATT_LOW          = 0x0020U,
    FAULT_BATT_CRITICAL     = 0x0040U,
    FAULT_TILT_EXCESSIVE    = 0x0080U,
    FAULT_TASK_WATCHDOG     = 0x0100U,
    FAULT_ESC_TIMEOUT       = 0x0200U
} fc_fault_flags_t;

typedef struct {
    float x;
    float y;
    float z;
} vec3f_t;

typedef struct {
    float w;
    float x;
    float y;
    float z;
} quatf_t;

typedef struct {
    uint32_t timestamp_us;
    vec3f_t  gyro_rad_s;
    vec3f_t  accel_m_s2;
    float    temp_c;
    bool     valid;
} fc_imu_sample_t;

typedef struct {
    uint32_t timestamp_ms;
    float    pressure_pa;
    float    temperature_c;
    float    altitude_m;
    float    vert_vel_mps;
    bool     valid;
} fc_baro_sample_t;

typedef struct {
    uint32_t timestamp_ms;
    double   lat_deg;
    double   lon_deg;
    float    alt_msl_m;
    float    vel_north_mps;
    float    vel_east_mps;
    float    vel_down_mps;
    float    hdop;
    uint8_t  fix_type;      /* 0: none, 2: 2D, 3: 3D */
    uint8_t  num_sats;
    bool     valid;
} fc_gps_sample_t;

typedef struct {
    uint32_t timestamp_ms;
    float    roll;          /* -1.0 .. +1.0 */
    float    pitch;         /* -1.0 .. +1.0 */
    float    yaw;           /* -1.0 .. +1.0 */
    float    throttle;      /*  0.0 .. +1.0 */
    bool     arm_switch;
    fc_flight_mode_t requested_mode;
    bool     rth_switch;
    bool     blackbox_switch;
    uint8_t  rssi_percent;
    uint8_t  link_quality;
    bool     failsafe;
    bool     valid;
} fc_rc_command_t;

typedef struct {
    uint32_t timestamp_us;
    quatf_t  q;
    float    roll_deg;
    float    pitch_deg;
    float    yaw_deg;
    vec3f_t  rates_dps;
    vec3f_t  gyro_bias_rad_s;
    float    alt_rel_m;
    float    climb_rate_mps;
} fc_attitude_state_t;

typedef struct {
    float    roll_cmd;
    float    pitch_cmd;
    float    yaw_cmd;
    float    throttle_cmd;
    uint16_t dshot_out[FC_MOTOR_COUNT];
    float    motor_norm[FC_MOTOR_COUNT];
    bool     saturated;
} fc_mixer_output_t;

typedef struct {
    float    voltage_v;
    float    current_a;
    float    mah_drawn;
    uint8_t  cell_count;
    float    cell_voltage_v;
    bool     low_warn;
    bool     crit_warn;
} fc_battery_state_t;

typedef struct {
    fc_arm_state_t   arm_state;
    fc_flight_mode_t flight_mode;
    uint32_t         fault_mask;
    uint32_t         uptime_ms;
    uint32_t         loop_jitter_us;
    uint8_t          cpu_load_pct;
    fc_battery_state_t battery;
    bool             home_set;
    double           home_lat_deg;
    double           home_lon_deg;
    float            home_alt_m;
} fc_system_status_t;

typedef struct {
    float target_roll_deg;
    float target_pitch_deg;
    float target_climb_mps;
    float target_alt_m;
    bool  alt_hold_active;
    bool  pos_hold_active;
} fc_nav_setpoint_t;

typedef struct {
    uint32_t timestamp_us;
    float    roll_deg;
    float    pitch_deg;
    float    yaw_deg;
    float    gyro_x_dps;
    float    gyro_y_dps;
    float    gyro_z_dps;
    float    rc_throttle;
    uint16_t motor[FC_MOTOR_COUNT];
    float    vbat_v;
    uint8_t  mode;
    uint8_t  armed;
} fc_blackbox_frame_t;

#endif /* FC_TYPES_H */
