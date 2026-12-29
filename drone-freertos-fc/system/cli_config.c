#include "cli_config.h"
#include "hal_bsp.h"
#include "imu_icm42688.h"
#include <stdio.h>
#include <string.h>

#define CLI_LINE_MAX    96U

static uint8_t s_uart_port = 3U;
static char    s_line_buf[CLI_LINE_MAX];
static uint8_t s_line_idx = 0U;

static void cli_print(const char *str)
{
    if (str != NULL) {
        (void)bsp_uart_write(s_uart_port, (const uint8_t *)str, strlen(str));
    }
}

static const char *mode_to_str(fc_flight_mode_t m)
{
    switch (m) {
    case FLIGHT_MODE_DISARMED:      return "DISARMED";
    case FLIGHT_MODE_ACRO:          return "ACRO";
    case FLIGHT_MODE_ANGLE:         return "ANGLE";
    case FLIGHT_MODE_ALT_HOLD:      return "ALT_HOLD";
    case FLIGHT_MODE_POS_HOLD:      return "POS_HOLD";
    case FLIGHT_MODE_RTH:           return "RTH";
    case FLIGHT_MODE_FAILSAFE_LAND: return "FAILSAFE_LAND";
    default:                        return "UNKNOWN";
    }
}

static void handle_command(const char *cmd, const fc_system_status_t *sys, const fc_attitude_state_t *att)
{
    char out[160];

    if (strcmp(cmd, "help") == 0) {
        cli_print("Commands: status, att, batt, cal_gyro, version, help\r\n");
    } else if (strcmp(cmd, "version") == 0) {
        snprintf(out, sizeof(out), "%s v%u.%u.%u\r\n",
                 FC_FIRMWARE_NAME,
                 FC_FIRMWARE_VERSION_MAJOR,
                 FC_FIRMWARE_VERSION_MINOR,
                 FC_FIRMWARE_VERSION_PATCH);
        cli_print(out);
    } else if (strcmp(cmd, "status") == 0 && sys != NULL) {
        snprintf(out, sizeof(out), "Mode=%s Armed=%u Faults=0x%04lX Uptime=%lums\r\n",
                 mode_to_str(sys->flight_mode),
                 (sys->arm_state == ARM_STATE_ARMED) ? 1U : 0U,
                 (unsigned long)sys->fault_mask,
                 (unsigned long)sys->uptime_ms);
        cli_print(out);
    } else if (strcmp(cmd, "att") == 0 && att != NULL) {
        snprintf(out, sizeof(out), "R=%.2f P=%.2f Y=%.2f Alt=%.2fm Vz=%.2fm/s\r\n",
                 (double)att->roll_deg,
                 (double)att->pitch_deg,
                 (double)att->yaw_deg,
                 (double)att->alt_rel_m,
                 (double)att->climb_rate_mps);
        cli_print(out);
    } else if (strcmp(cmd, "batt") == 0 && sys != NULL) {
        snprintf(out, sizeof(out), "Vbat=%.2fV (%uS, %.2fV/cell) Curr=%.1fA Drawn=%.0fmAh\r\n",
                 (double)sys->battery.voltage_v,
                 sys->battery.cell_count,
                 (double)sys->battery.cell_voltage_v,
                 (double)sys->battery.current_a,
                 (double)sys->battery.mah_drawn);
        cli_print(out);
    } else if (strcmp(cmd, "cal_gyro") == 0) {
        if (sys != NULL && sys->arm_state == ARM_STATE_ARMED) {
            cli_print("ERR: Disarm before gyro calibration\r\n");
        } else if (imu_icm42688_calibrate_gyro(500U)) {
            cli_print("OK: Gyro calibrated\r\n");
        } else {
            cli_print("ERR: Gyro calibration failed (motion detected)\r\n");
        }
    } else if (cmd[0] != '\0') {
        cli_print("Unknown command. Type 'help'\r\n");
    }
}

void cli_config_init(uint8_t uart_port)
{
    s_uart_port = uart_port;
    s_line_idx = 0U;
    memset(s_line_buf, 0, sizeof(s_line_buf));
}

void cli_config_poll(const fc_system_status_t *sys, const fc_attitude_state_t *att)
{
    uint8_t rx[32];
    size_t n = bsp_uart_read_available(s_uart_port, rx, sizeof(rx));

    for (size_t i = 0U; i < n; i++) {
        char ch = (char)rx[i];
        if (ch == '\r' || ch == '\n') {
            s_line_buf[s_line_idx] = '\0';
            if (s_line_idx > 0U) {
                handle_command(s_line_buf, sys, att);
                s_line_idx = 0U;
            }
        } else if (s_line_idx < (CLI_LINE_MAX - 1U)) {
            s_line_buf[s_line_idx++] = ch;
        }
    }
}
