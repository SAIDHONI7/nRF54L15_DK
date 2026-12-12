/*
 * Bare Metal LED blink for nRF54L15 DK.
 * Uses only the nrfx GPIO HAL (header-only), no Zephyr kernel/RTOS calls.
 *
 * nRF54L15 DK LEDs (all on port P2):
 *   LED0 = P2.09, LED1 = P2.10, LED2 = P2.07, LED3 = P2.08
 */
#include <stdint.h>
#include <hal/nrf_gpio.h>

#define LED0_PIN NRF_GPIO_PIN_MAP(2, 9)
#define LED1_PIN NRF_GPIO_PIN_MAP(2, 10)
#define LED2_PIN NRF_GPIO_PIN_MAP(2, 7)
#define LED3_PIN NRF_GPIO_PIN_MAP(2, 8)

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
	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_cfg_output(LED1_PIN);
	nrf_gpio_cfg_output(LED2_PIN);
	nrf_gpio_cfg_output(LED3_PIN);

	/* Start with all LEDs off (LEDs are active high on this DK). */
	nrf_gpio_pin_clear(LED0_PIN);
	nrf_gpio_pin_clear(LED1_PIN);
	nrf_gpio_pin_clear(LED2_PIN);
	nrf_gpio_pin_clear(LED3_PIN);

	while (1) {
		nrf_gpio_pin_toggle(LED0_PIN);
		delay_ms(500);
	}

	return 0;
}
