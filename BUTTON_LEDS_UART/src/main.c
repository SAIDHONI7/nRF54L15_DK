/*
 * Bare Metal: BUTTON n held  ->  LED n blinks, and a message is printed on UART.
 * (n = 0..3, all four work independently.)
 *
 * Uses only the nrfx HAL (header-only): no Zephyr kernel, no UART driver.
 *
 * ---------------------------------------------------------------------------
 * PINS - EDIT HERE if you want to change or add a button / LED
 * ---------------------------------------------------------------------------
 * LEDs    (verified in Nordic's DK user guide):
 *   LED0 = P2.09, LED1 = P1.10, LED2 = P2.07, LED3 = P1.14
 * Buttons (NOT verified - check against the board file):
 *   BUTTON0 = P1.13, BUTTON1 = P1.09, BUTTON2 = P1.08, BUTTON3 = P0.04
 *   Assumed active low (pressed = pin reads 0) with internal pull-up.
 * UART:
 *   UARTE20, TX = P1.04, RX = P1.05 (DK "Serial Port 1"), 115200 8N1.
 */
#include <stdint.h>
#include <stddef.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_uarte.h>

#define NUM_KEYS 4

static const uint32_t led_pin[NUM_KEYS] = {
	NRF_GPIO_PIN_MAP(2, 9),   /* LED0 */
	NRF_GPIO_PIN_MAP(1, 10),  /* LED1 */
	NRF_GPIO_PIN_MAP(2, 7),   /* LED2 */
	NRF_GPIO_PIN_MAP(1, 14),  /* LED3 */
};

static const uint32_t btn_pin[NUM_KEYS] = {
	NRF_GPIO_PIN_MAP(1, 13),  /* BUTTON0 */
	NRF_GPIO_PIN_MAP(1, 9),   /* BUTTON1 */
	NRF_GPIO_PIN_MAP(1, 8),   /* BUTTON2 */
	NRF_GPIO_PIN_MAP(0, 4),   /* BUTTON3 */
};

/* Text printed on the UART. Edit these to change the messages. */
static const char *const press_msg[NUM_KEYS] = {
	"BUTTON0 pressed  -> LED0 blinking\r\n",
	"BUTTON1 pressed  -> LED1 blinking\r\n",
	"BUTTON2 pressed  -> LED2 blinking\r\n",
	"BUTTON3 pressed  -> LED3 blinking\r\n",
};

static const char *const release_msg[NUM_KEYS] = {
	"BUTTON0 released -> LED0 off\r\n",
	"BUTTON1 released -> LED1 off\r\n",
	"BUTTON2 released -> LED2 off\r\n",
	"BUTTON3 released -> LED3 off\r\n",
};

#define UART_TX_PIN NRF_GPIO_PIN_MAP(1, 4)
#define UART_RX_PIN NRF_GPIO_PIN_MAP(1, 5)
#define UART_REG    NRF_UARTE20

#define TICK_MS          10   /* how often buttons are checked */
#define BLINK_HALF_TICKS 10   /* toggle LED every 10 ticks = ~100 ms */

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

/* Print a string. EasyDMA reads from RAM, so the text is copied to a RAM buffer. */
static void uart_print(const char *s)
{
	static uint8_t txbuf[64];
	size_t len = 0;
	uint32_t guard;

	while (s[len] != '\0' && len < sizeof(txbuf)) {
		txbuf[len] = (uint8_t)s[len];
		len++;
	}
	if (len == 0) {
		return;
	}

	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_ENDTX);
	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_TXSTOPPED);
	nrf_uarte_tx_buffer_set(UART_REG, txbuf, len);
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
	uint32_t ticks[NUM_KEYS] = { 0 };
	uint8_t was_pressed[NUM_KEYS] = { 0 };

	for (int i = 0; i < NUM_KEYS; i++) {
		nrf_gpio_cfg_output(led_pin[i]);
		nrf_gpio_pin_clear(led_pin[i]);                      /* LED off */
		nrf_gpio_cfg_input(btn_pin[i], NRF_GPIO_PIN_PULLUP);
	}

	uart_init();
	uart_print("\r\nReady. Hold BUTTON0..3 to blink LED0..3.\r\n");

	while (1) {
		for (int i = 0; i < NUM_KEYS; i++) {
			uint8_t pressed = (nrf_gpio_pin_read(btn_pin[i]) == 0);

			if (pressed) {
				if (!was_pressed[i]) {
					uart_print(press_msg[i]);     /* just pressed */
				}
				if (++ticks[i] >= BLINK_HALF_TICKS) {
					ticks[i] = 0;
					nrf_gpio_pin_toggle(led_pin[i]);
				}
			} else {
				if (was_pressed[i]) {
					uart_print(release_msg[i]);   /* just released */
				}
				ticks[i] = 0;
				nrf_gpio_pin_clear(led_pin[i]);
			}
			was_pressed[i] = pressed;
		}
		delay_ms(TICK_MS);
	}

	return 0;
}
