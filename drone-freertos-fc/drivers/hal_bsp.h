#ifndef HAL_BSP_H
#define HAL_BSP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================================
 * Board Support Package / Hardware Abstraction Layer (STM32F4/F7/H7)
 * ============================================================================ */

typedef enum {
    BSP_OK = 0,
    BSP_ERR_TIMEOUT = -1,
    BSP_ERR_BUS = -2,
    BSP_ERR_PARAM = -3,
    BSP_ERR_BUSY = -4
} bsp_status_t;

typedef enum {
    BSP_LED_STATUS = 0,
    BSP_LED_ERROR  = 1,
    BSP_LED_ARMED  = 2
} bsp_led_t;

/* Core initialization & timing */
void bsp_init(void);
uint32_t bsp_micros(void);
uint32_t bsp_millis(void);
void bsp_delay_us(uint32_t us);

/* SPI interface (IMU) */
bsp_status_t bsp_spi_transfer(uint8_t bus_id, const uint8_t *tx, uint8_t *rx, size_t len, uint32_t timeout_ms);
void bsp_spi_cs_set(uint8_t bus_id, bool active_low);

/* I2C interface (Barometer / Magnetometer) */
bsp_status_t bsp_i2c_write_reg(uint8_t bus_id, uint8_t dev_addr, uint8_t reg, const uint8_t *data, size_t len);
bsp_status_t bsp_i2c_read_reg(uint8_t bus_id, uint8_t dev_addr, uint8_t reg, uint8_t *data, size_t len);

/* UART interface (RC, GPS, Telemetry) */
bsp_status_t bsp_uart_write(uint8_t port_id, const uint8_t *data, size_t len);
size_t bsp_uart_read_available(uint8_t port_id, uint8_t *out_buf, size_t max_len);

/* DShot Timer DMA interface */
bsp_status_t bsp_dshot_dma_start(const uint16_t *motor_dma_frames, uint8_t motor_count, uint8_t bit_len);

/* ADC Battery & Current Sensing */
float bsp_adc_read_vbat_v(void);
float bsp_adc_read_current_a(void);

/* LEDs & Buzzer */
void bsp_led_set(bsp_led_t led, bool on);
void bsp_led_toggle(bsp_led_t led);
void bsp_buzzer_set(bool on);

/* Independent Watchdog & Flash */
void bsp_iwdg_init(uint32_t timeout_ms);
void bsp_iwdg_kick(void);
bsp_status_t bsp_flash_write_sector(uint32_t offset, const void *data, size_t len);

/* System fault handler */
void bsp_system_halt(void);

#endif /* HAL_BSP_H */
