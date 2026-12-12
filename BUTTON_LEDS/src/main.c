/*
 * Bare Metal: while BUTTON n is held down, LED n blinks (n = 0..3).
 * Release the button and LED n turns off. All four work independently.
 * Uses only the nrfx GPIO HAL (header-only), no Zephyr kernel/RTOS calls.
 *
 * nRF54L15 DK pins:
 *   LEDs    (verified in Nordic's DK user guide):
 *     LED0 = P2.09, LED1 = P1.10, LED2 = P2.07, LED3 = P1.14
 *   Buttons (NOT verified - check against the board file, see README steps):
 *     BUTTON0 = P1.13, BUTTON1 = P1.09, BUTTON2 = P1.08, BUTTON3 = P0.04
 *   Buttons are assumed active low (pressed = pin reads 0) with internal pull-up.
 */
#include <stdint.h>
#include <hal/nrf_gpio.h>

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

int main(void)
{
	uint32_t ticks[NUM_KEYS] = { 0 };

	for (int i = 0; i < NUM_KEYS; i++) {
		nrf_gpio_cfg_output(led_pin[i]);
		nrf_gpio_pin_clear(led_pin[i]);               /* LED off */
		nrf_gpio_cfg_input(btn_pin[i], NRF_GPIO_PIN_PULLUP);
	}

	while (1) {
		for (int i = 0; i < NUM_KEYS; i++) {
			if (nrf_gpio_pin_read(btn_pin[i]) == 0) {   /* pressed */
				if (++ticks[i] >= BLINK_HALF_TICKS) {
					ticks[i] = 0;
					nrf_gpio_pin_toggle(led_pin[i]);
				}
			} else {                                    /* released */
				ticks[i] = 0;
				nrf_gpio_pin_clear(led_pin[i]);
			}
		}
		delay_ms(TICK_MS);
	}

	return 0;
}
