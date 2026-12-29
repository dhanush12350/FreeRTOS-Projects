#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "event_groups.h"

#include "fc_config.h"
#include "fc_types.h"
#include "hal_bsp.h"
#include "imu_icm42688.h"
#include "baro_bmp388.h"
#include "gps_ublox.h"
#include "rc_crsf.h"
#include "esc_dshot.h"
#include "attitude_ekf.h"
#include "pid_controller.h"
#include "mixer_nav.h"
#include "flight_fsm.h"
#include "telemetry_mavlink.h"
#include "blackbox_logger.h"

#include <string.h>

/* ============================================================================
 * Global Shared State Protected by Mutexes / Critical Sections
 * ============================================================================ */

uint32_t SystemCoreClock = 480000000U;

static SemaphoreHandle_t  s_state_mutex    = NULL;
static EventGroupHandle_t s_wdt_event_grp  = NULL;

static fc_rc_command_t    s_shared_rc      = { 0 };
static fc_attitude_state_t s_shared_att    = { 0 };
static fc_gps_sample_t    s_shared_gps     = { 0 };
static fc_nav_setpoint_t  s_shared_nav     = { 0 };
static fc_system_status_t s_shared_sys     = { 0 };

static volatile bool      s_imu_healthy    = false;
static volatile bool      s_baro_healthy   = false;
static uint32_t           s_imu_fail_cnt   = 0U;

/* Static allocation buffers for Idle and Timer tasks */
static StaticTask_t s_idle_task_tcb;
static StackType_t  s_idle_task_stack[configMINIMAL_STACK_SIZE];
static StaticTask_t s_timer_task_tcb;
static StackType_t  s_timer_task_stack[configTIMER_TASK_STACK_DEPTH];

/* ============================================================================
 * FreeRTOS Task Implementations
 * ============================================================================ */

static void vImuControlTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000U / FC_IMU_LOOP_HZ);

    fc_imu_sample_t imu_sample;
    fc_rc_command_t rc_local;
    fc_nav_setpoint_t nav_local;
    fc_system_status_t sys_local;
    fc_attitude_state_t att_local;
    fc_mixer_output_t mix_out;

    uint32_t loop_counter = 0U;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, (xPeriod > 0U) ? xPeriod : 1U);
        uint32_t t_start_us = bsp_micros();

        if (imu_icm42688_read_sample(&imu_sample) && imu_sample.valid) {
            s_imu_fail_cnt = 0U;
            s_imu_healthy = true;
            attitude_ekf_update_imu(&imu_sample, FC_IMU_DT_SEC);
        } else {
            s_imu_fail_cnt++;
            if (s_imu_fail_cnt > 10U) {
                s_imu_healthy = false;
            }
        }

        attitude_ekf_get_state(&att_local);

        if (xSemaphoreTake(s_state_mutex, 0) == pdTRUE) {
            rc_local  = s_shared_rc;
            nav_local = s_shared_nav;
            sys_local = s_shared_sys;
            s_shared_att = att_local;
            xSemaphoreGive(s_state_mutex);
        }

        bool armed = (sys_local.arm_state == ARM_STATE_ARMED);
        float roll_cmd = 0.0f, pitch_cmd = 0.0f, yaw_cmd = 0.0f;

        pid_controller_update(
            &rc_local,
            &att_local,
            &nav_local,
            sys_local.flight_mode,
            armed,
            FC_IMU_DT_SEC,
            &roll_cmd,
            &pitch_cmd,
            &yaw_cmd
        );

        float throttle_cmd = rc_local.throttle;
        if (nav_local.alt_hold_active && armed) {
            throttle_cmd = 0.42f + (nav_local.target_climb_mps * 0.08f);
        }

        mixer_nav_mix_quad_x(throttle_cmd, roll_cmd, pitch_cmd, yaw_cmd, armed, &mix_out);
        esc_dshot_write_motors(mix_out.dshot_out, armed);

        /* Decimate Blackbox logging to 100 Hz (every 10th IMU loop) */
        if ((loop_counter % 10U) == 0U && armed && rc_local.blackbox_switch) {
            fc_blackbox_frame_t bb;
            bb.timestamp_us = t_start_us;
            bb.roll_deg     = att_local.roll_deg;
            bb.pitch_deg    = att_local.pitch_deg;
            bb.yaw_deg      = att_local.yaw_deg;
            bb.gyro_x_dps   = att_local.rates_dps.x;
            bb.gyro_y_dps   = att_local.rates_dps.y;
            bb.gyro_z_dps   = att_local.rates_dps.z;
            bb.rc_throttle  = rc_local.throttle;
            memcpy(bb.motor, mix_out.dshot_out, sizeof(bb.motor));
            bb.vbat_v       = sys_local.battery.voltage_v;
            bb.mode         = (uint8_t)sys_local.flight_mode;
            bb.armed        = armed ? 1U : 0U;
            (void)blackbox_logger_push(&bb);
        }

        loop_counter++;
        (void)xEventGroupSetBits(s_wdt_event_grp, FC_WDT_BIT_IMU);
    }
}

static void vRcReceiverTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000U / FC_RC_LOOP_HZ);

    fc_rc_command_t rc_cmd;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        (void)rc_crsf_poll(&rc_cmd, now_ms);

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2U)) == pdTRUE) {
            s_shared_rc = rc_cmd;
            xSemaphoreGive(s_state_mutex);
        }

        (void)xEventGroupSetBits(s_wdt_event_grp, FC_WDT_BIT_RC);
    }
}

static void vBaroNavTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000U / FC_BARO_NAV_LOOP_HZ);

    fc_baro_sample_t baro;
    fc_gps_sample_t gps;
    fc_rc_command_t rc_local;
    fc_attitude_state_t att_local;
    fc_system_status_t sys_local;
    fc_nav_setpoint_t nav_out;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        if (baro_bmp388_update(&baro, FC_NAV_DT_SEC) && baro.valid) {
            s_baro_healthy = true;
            attitude_ekf_update_baro(&baro, FC_NAV_DT_SEC);
        } else {
            s_baro_healthy = false;
        }

        (void)gps_ublox_poll(&gps);

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2U)) == pdTRUE) {
            rc_local  = s_shared_rc;
            att_local = s_shared_att;
            sys_local = s_shared_sys;
            s_shared_gps = gps;
            xSemaphoreGive(s_state_mutex);
        }

        mixer_nav_update_navigation(&rc_local, &att_local, &gps, &sys_local, FC_NAV_DT_SEC, &nav_out);

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2U)) == pdTRUE) {
            s_shared_nav = nav_out;
            xSemaphoreGive(s_state_mutex);
        }

        (void)xEventGroupSetBits(s_wdt_event_grp, FC_WDT_BIT_NAV);
    }
}

static void vFsmSafetyTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000U / FC_FSM_LOOP_HZ);

    fc_rc_command_t rc_local;
    fc_attitude_state_t att_local;
    fc_gps_sample_t gps_local;
    fc_system_status_t sys_out;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2U)) == pdTRUE) {
            rc_local  = s_shared_rc;
            att_local = s_shared_att;
            gps_local = s_shared_gps;
            xSemaphoreGive(s_state_mutex);
        }

        flight_fsm_update(
            &rc_local,
            &att_local,
            &gps_local,
            s_imu_healthy,
            s_baro_healthy,
            FC_FSM_DT_SEC,
            now_ms,
            &sys_out
        );

        /* Supervise critical tasks before kicking hardware IWDG */
        EventBits_t bits = xEventGroupGetBits(s_wdt_event_grp);
        if ((bits & FC_WDT_BIT_ALL) == FC_WDT_BIT_ALL) {
            xEventGroupClearBits(s_wdt_event_grp, FC_WDT_BIT_ALL);
            bsp_iwdg_kick();
        } else {
            sys_out.fault_mask |= FAULT_TASK_WATCHDOG;
        }

        /* Buzzer warning on critical battery or failsafe */
        bool warn_beep = sys_out.battery.crit_warn || (sys_out.flight_mode == FLIGHT_MODE_FAILSAFE_LAND);
        bsp_buzzer_set(warn_beep && ((now_ms / 250U) % 2U == 0U));

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2U)) == pdTRUE) {
            s_shared_sys = sys_out;
            xSemaphoreGive(s_state_mutex);
        }
    }
}

static void vTelemetryTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000U / FC_TELEMETRY_LOOP_HZ);

    fc_system_status_t sys_local;
    fc_attitude_state_t att_local;
    fc_gps_sample_t gps_local;
    uint32_t tick_cnt = 0U;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2U)) == pdTRUE) {
            sys_local = s_shared_sys;
            att_local = s_shared_att;
            gps_local = s_shared_gps;
            xSemaphoreGive(s_state_mutex);
        }

        telemetry_mavlink_send_attitude(&att_local, now_ms);

        if ((tick_cnt % 4U) == 0U) {
            telemetry_mavlink_send_gps(&gps_local, now_ms);
        }
        if ((tick_cnt % 20U) == 0U) {
            telemetry_mavlink_send_heartbeat(&sys_local);
            telemetry_mavlink_send_sys_status(&sys_local);
            bsp_led_toggle(BSP_LED_STATUS);
        }

        tick_cnt++;
    }
}

static void vBlackboxTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000U / FC_BLACKBOX_LOOP_HZ);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        (void)blackbox_logger_flush_batch(32U);
    }
}

/* ============================================================================
 * FreeRTOS Hooks & Static Allocation Support
 * ============================================================================ */

void vApplicationIdleHook(void)
{
    __asm volatile ("wfi");
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    bsp_system_halt();
}

void vApplicationMallocFailedHook(void)
{
    bsp_system_halt();
}

void fc_assert_failed(const char *file, uint32_t line)
{
    (void)file;
    (void)line;
    bsp_system_halt();
}

void vApplicationGetIdleTaskMemory(
    StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer,
    uint32_t *pulIdleTaskStackSize)
{
    *ppxIdleTaskTCBBuffer   = &s_idle_task_tcb;
    *ppxIdleTaskStackBuffer = s_idle_task_stack;
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(
    StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer,
    uint32_t *pulTimerTaskStackSize)
{
    *ppxTimerTaskTCBBuffer   = &s_timer_task_tcb;
    *ppxTimerTaskStackBuffer = s_timer_task_stack;
    *pulTimerTaskStackSize   = configTIMER_TASK_STACK_DEPTH;
}

/* ============================================================================
 * Application Entry Point
 * ============================================================================ */

int main(void)
{
    bsp_init();

    /* Initialize hardware drivers */
    s_imu_healthy  = imu_icm42688_init(FC_SPI_IMU_BUS);
    if (s_imu_healthy) {
        (void)imu_icm42688_calibrate_gyro(500U);
    }
    s_baro_healthy = baro_bmp388_init(FC_I2C_BARO_BUS, BMP388_I2C_ADDR_PRIMARY);
    gps_ublox_init(FC_UART_GPS_PORT);
    rc_crsf_init(FC_UART_RC_PORT);
    esc_dshot_init();

    /* Initialize flight control & system modules */
    attitude_ekf_init(NULL);
    pid_controller_init(NULL);
    mixer_nav_init();
    flight_fsm_init();
    telemetry_mavlink_init(FC_UART_TELEM_PORT);
    blackbox_logger_init();

    /* Create RTOS synchronization primitives */
    s_state_mutex   = xSemaphoreCreateMutex();
    s_wdt_event_grp = xEventGroupCreate();
    configASSERT(s_state_mutex != NULL);
    configASSERT(s_wdt_event_grp != NULL);

    /* Create real-time flight controller tasks */
    xTaskCreate(vImuControlTask, "ImuCtrl",   FC_STACK_IMU_CONTROL, NULL, FC_PRIO_IMU_CONTROL, NULL);
    xTaskCreate(vRcReceiverTask, "RcRecv",    FC_STACK_RC_RECEIVER, NULL, FC_PRIO_RC_RECEIVER, NULL);
    xTaskCreate(vBaroNavTask,    "BaroNav",   FC_STACK_BARO_NAV,    NULL, FC_PRIO_BARO_NAV,    NULL);
    xTaskCreate(vFsmSafetyTask,  "FsmSafety", FC_STACK_FSM_SAFETY,  NULL, FC_PRIO_FSM_SAFETY,  NULL);
    xTaskCreate(vTelemetryTask,  "Telemetry", FC_STACK_TELEMETRY,   NULL, FC_PRIO_TELEMETRY,   NULL);
    xTaskCreate(vBlackboxTask,   "Blackbox",  FC_STACK_BLACKBOX,    NULL, FC_PRIO_BLACKBOX,    NULL);

    /* Arm hardware watchdog (500 ms timeout) and start scheduler */
    bsp_iwdg_init(500U);
    vTaskStartScheduler();

    for (;;) {
        bsp_system_halt();
    }
}
