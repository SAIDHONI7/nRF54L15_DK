#include <stdint.h>
#include <hal/nrf_gpio.h>

/* nRF54L15 DK LEDs: LED0=P2.09, LED1=P1.10, LED2=P2.07, LED3=P1.14 */
#define LED0_PIN NRF_GPIO_PIN_MAP(2, 9)
#define LED1_PIN NRF_GPIO_PIN_MAP(1, 10)
#define LED2_PIN NRF_GPIO_PIN_MAP(2, 7)
#define LED3_PIN NRF_GPIO_PIN_MAP(1, 14)

static const uint32_t leds[] = { LED0_PIN, LED1_PIN, LED2_PIN, LED3_PIN };
#define NUM_LEDS (sizeof(leds) / sizeof(leds[0]))

/* Rough busy-wait delay (approximate timing) */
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
	for (uint32_t i = 0; i < NUM_LEDS; i++) {
		nrf_gpio_cfg_output(leds[i]);
		nrf_gpio_pin_clear(leds[i]);
	}

	while (1) {
		for (uint32_t i = 0; i < NUM_LEDS; i++) {
			nrf_gpio_pin_toggle(leds[i]);
		}
		delay_ms(500);
	}

	return 0;
}