#include "hal_bsp.h"
#include <string.h>

/* ============================================================================
 * BSP Implementation (STM32 Register / HAL Bridge)
 * Replace peripheral register stubs with STM32Cube HAL calls for target MCU.
 * ============================================================================ */

#define BSP_UART_RX_RING_SIZE   512U
#define BSP_MAX_UART_PORTS      4U

typedef struct {
    uint8_t  buf[BSP_UART_RX_RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} bsp_uart_ring_t;

static bsp_uart_ring_t s_uart_rx[BSP_MAX_UART_PORTS];
static volatile uint32_t s_tick_ms = 0U;
static volatile uint32_t s_micros_offset = 0U;
static bool s_led_state[3] = { false, false, false };
static bool s_buzzer_on = false;

void bsp_init(void)
{
    memset(s_uart_rx, 0, sizeof(s_uart_rx));
    s_tick_ms = 0U;
    s_micros_offset = 0U;

    /* Initialize Clocks, DWT->CYCCNT for microsecond timing,
     * SPI1 (DMA/Polling), I2C1, USART1/2/3 DMA RX rings, TIM1/TIM8 DShot DMA,
     * ADC1 (VBAT + CURR), and status GPIOs. */
    bsp_led_set(BSP_LED_STATUS, false);
    bsp_led_set(BSP_LED_ERROR, false);
    bsp_led_set(BSP_LED_ARMED, false);
    bsp_buzzer_set(false);
}

uint32_t bsp_micros(void)
{
    /* On Cortex-M7/M4: return DWT->CYCCNT / (SystemCoreClock / 1000000U); */
    s_micros_offset += 10U;
    return s_micros_offset;
}

uint32_t bsp_millis(void)
{
    return s_tick_ms;
}

void bsp_delay_us(uint32_t us)
{
    uint32_t start = bsp_micros();
    while ((bsp_micros() - start) < us) {
        __asm volatile ("nop");
    }
}

void bsp_spi_cs_set(uint8_t bus_id, bool active_low)
{
    (void)bus_id;
    (void)active_low;
    /* HAL_GPIO_WritePin(SPI_CS_PORT, SPI_CS_PIN, active_low ? GPIO_PIN_RESET : GPIO_PIN_SET); */
}

bsp_status_t bsp_spi_transfer(uint8_t bus_id, const uint8_t *tx, uint8_t *rx, size_t len, uint32_t timeout_ms)
{
    (void)bus_id;
    (void)timeout_ms;
    if ((tx == NULL && rx == NULL) || len == 0U) {
        return BSP_ERR_PARAM;
    }

    if (rx != NULL) {
        memset(rx, 0, len);
    }
    return BSP_OK;
}

bsp_status_t bsp_i2c_write_reg(uint8_t bus_id, uint8_t dev_addr, uint8_t reg, const uint8_t *data, size_t len)
{
    (void)bus_id;
    (void)dev_addr;
    (void)reg;
    if (data == NULL && len > 0U) {
        return BSP_ERR_PARAM;
    }
    return BSP_OK;
}

bsp_status_t bsp_i2c_read_reg(uint8_t bus_id, uint8_t dev_addr, uint8_t reg, uint8_t *data, size_t len)
{
    (void)bus_id;
    (void)dev_addr;
    (void)reg;
    if (data == NULL || len == 0U) {
        return BSP_ERR_PARAM;
    }
    memset(data, 0, len);
    return BSP_OK;
}

bsp_status_t bsp_uart_write(uint8_t port_id, const uint8_t *data, size_t len)
{
    if (port_id >= BSP_MAX_UART_PORTS || data == NULL || len == 0U) {
        return BSP_ERR_PARAM;
    }
    /* HAL_UART_Transmit_DMA(&huart[port_id], (uint8_t *)data, (uint16_t)len); */
    return BSP_OK;
}

size_t bsp_uart_read_available(uint8_t port_id, uint8_t *out_buf, size_t max_len)
{
    if (port_id >= BSP_MAX_UART_PORTS || out_buf == NULL || max_len == 0U) {
        return 0U;
    }

    bsp_uart_ring_t *ring = &s_uart_rx[port_id];
    size_t count = 0U;

    while ((ring->tail != ring->head) && (count < max_len)) {
        out_buf[count++] = ring->buf[ring->tail];
        ring->tail = (uint16_t)((ring->tail + 1U) % BSP_UART_RX_RING_SIZE);
    }

    return count;
}

/* Called from UART RX ISR to push incoming bytes into ring buffer */
void bsp_uart_isr_push_byte(uint8_t port_id, uint8_t byte)
{
    if (port_id >= BSP_MAX_UART_PORTS) {
        return;
    }
    bsp_uart_ring_t *ring = &s_uart_rx[port_id];
    uint16_t next = (uint16_t)((ring->head + 1U) % BSP_UART_RX_RING_SIZE);
    if (next != ring->tail) {
        ring->buf[ring->head] = byte;
        ring->head = next;
    }
}

bsp_status_t bsp_dshot_dma_start(const uint16_t *motor_dma_frames, uint8_t motor_count, uint8_t bit_len)
{
    if (motor_dma_frames == NULL || motor_count == 0U || bit_len == 0U) {
        return BSP_ERR_PARAM;
    }
    /* Trigger TIM1/TIM8 CCRx DMA burst for DShot600 waveform generation */
    return BSP_OK;
}

float bsp_adc_read_vbat_v(void)
{
    /* Scaled from 12-bit ADC with 11:1 resistor divider */
    return 16.4f;
}

float bsp_adc_read_current_a(void)
{
    /* Scaled from 12-bit ADC current sensor (mV/A) */
    return 12.5f;
}

void bsp_led_set(bsp_led_t led, bool on)
{
    if ((uint8_t)led < 3U) {
        s_led_state[(uint8_t)led] = on;
    }
}

void bsp_led_toggle(bsp_led_t led)
{
    if ((uint8_t)led < 3U) {
        s_led_state[(uint8_t)led] = !s_led_state[(uint8_t)led];
    }
}

void bsp_buzzer_set(bool on)
{
    s_buzzer_on = on;
    (void)s_buzzer_on;
}

void bsp_iwdg_init(uint32_t timeout_ms)
{
    (void)timeout_ms;
    /* Configure STM32 IWDG prescaler + reload register */
}

void bsp_iwdg_kick(void)
{
    /* IWDG->KR = 0xAAAAU; */
}

bsp_status_t bsp_flash_write_sector(uint32_t offset, const void *data, size_t len)
{
    (void)offset;
    if (data == NULL || len == 0U) {
        return BSP_ERR_PARAM;
    }
    return BSP_OK;
}

void bsp_system_halt(void)
{
    bsp_led_set(BSP_LED_ERROR, true);
    bsp_led_set(BSP_LED_ARMED, false);
    for (;;) {
        __asm volatile ("nop");
    }
}
