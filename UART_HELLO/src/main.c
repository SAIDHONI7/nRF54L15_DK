/*
 * Bare Metal: send "Hello from nRF54L15!" over UART every second.
 *
 * Uses only the nrfx HAL (header-only): no Zephyr kernel, no UART driver.
 * UARTE20 on P1.04 (TX) / P1.05 (RX) = the DK's "Serial Port 1"
 * (Nordic DK user guide). Open that COM port at 115200, 8N1.
 * LED0 (P2.09) toggles after every message so you can see the code is running.
 */
#include <stdint.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_uarte.h>

#define UART_TX_PIN NRF_GPIO_PIN_MAP(1, 4)
#define UART_RX_PIN NRF_GPIO_PIN_MAP(1, 5)
#define LED0_PIN    NRF_GPIO_PIN_MAP(2, 9)
#define UART_REG    NRF_UARTE20

/* EasyDMA reads the buffer from RAM: keep it NON-const. */
static uint8_t msg[] = "Hello from nRF54L15!\r\n";

/* Rough busy-wait delay (approximate, not exact timing). */
static void delay_ms(uint32_t ms)
{
	while (ms--) {
		for (volatile uint32_t i = 0; i < 8000; i++) {
			__asm volatile("nop");
		}
	}
}

static void uart_init(void)
{
	/* TX idles high, RX is an input. */
	nrf_gpio_pin_set(UART_TX_PIN);
	nrf_gpio_cfg_output(UART_TX_PIN);
	nrf_gpio_cfg_input(UART_RX_PIN, NRF_GPIO_PIN_NOPULL);

	nrf_uarte_baudrate_set(UART_REG, NRF_UARTE_BAUDRATE_115200);
	nrf_uarte_txrx_pins_set(UART_REG, UART_TX_PIN, UART_RX_PIN);
	nrf_uarte_enable(UART_REG);
}

static void uart_send(uint8_t *data, size_t len)
{
	uint32_t guard;

	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_ENDTX);
	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_TXSTOPPED);
	nrf_uarte_tx_buffer_set(UART_REG, data, len);
	nrf_uarte_task_trigger(UART_REG, NRF_UARTE_TASK_STARTTX);

	/* Wait for the transfer to finish (with a timeout so we never hang). */
	guard = 2000000;
	while (!nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_ENDTX) && --guard) {
	}

	nrf_uarte_task_trigger(UART_REG, NRF_UARTE_TASK_STOPTX);
	guard = 2000000;
	while (!nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_TXSTOPPED) && --guard) {
	}
}

int main(void)
{
	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_pin_clear(LED0_PIN);

	uart_init();

	while (1) {
		uart_send(msg, sizeof(msg) - 1);   /* -1: don't send the trailing '\0' */
		nrf_gpio_pin_toggle(LED0_PIN);
		delay_ms(1000);
	}

	return 0;
}
