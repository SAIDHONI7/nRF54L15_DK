/*
 * Bare Metal I2C bus scanner for the nRF54L15 DK.
 *
 * Every 3 seconds it tries every 7-bit address (0x08..0x77). For each device
 * that answers (ACK) it prints the address and the value of register 0x00 on
 * the UART, so you can check wiring and see which sensor is on the bus.
 *
 * Uses only the nrfx HAL (header-only): no Zephyr kernel, no I2C driver.
 *
 * ---------------------------------------------------------------------------
 * PINS / INSTANCES - EDIT HERE
 * ---------------------------------------------------------------------------
 * I2C : TWIM21, SCL = P1.11, SDA = P1.10, 100 kHz.
 *       (NOT verified on your DK. Nordic forum reports TWIM21 + SCL P1.11 work;
 *        SDA must be on the same port as SCL; SCL should be a "clock pin";
 *        TWIM is not available on port 2.)
 * UART: UARTE20, TX = P1.04, RX = P1.05 (DK "Serial Port 1"), 115200 8N1.
 *       UARTE20 and TWIM20 share hardware, so do not use TWIM20 with this UART.
 * LED0: P2.09 toggles after each scan (shows the program is running).
 */
#include <stdint.h>
#include <stddef.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_uarte.h>
#include <hal/nrf_twim.h>

/* ---- I2C settings ---- */
#define I2C_REG      NRF_TWIM21
#define I2C_SCL_PIN  NRF_GPIO_PIN_MAP(1, 11)
#define I2C_SDA_PIN  NRF_GPIO_PIN_MAP(1, 10)
#define I2C_FREQ     NRF_TWIM_FREQ_100K
#define READ_REG     0x00     /* register read from each device that answers */

/* ---- UART settings ---- */
#define UART_REG     NRF_UARTE20
#define UART_TX_PIN  NRF_GPIO_PIN_MAP(1, 4)
#define UART_RX_PIN  NRF_GPIO_PIN_MAP(1, 5)

#define LED0_PIN     NRF_GPIO_PIN_MAP(2, 9)

/* Rough busy-wait delay (approximate, not exact timing). */
static void delay_ms(uint32_t ms)
{
	while (ms--) {
		for (volatile uint32_t i = 0; i < 8000; i++) {
			__asm volatile("nop");
		}
	}
}

/* ======================= UART (transmit only) ======================= */
static void uart_init(void)
{
	nrf_gpio_pin_set(UART_TX_PIN);                 /* TX idles high */
	nrf_gpio_cfg_output(UART_TX_PIN);
	nrf_gpio_cfg_input(UART_RX_PIN, NRF_GPIO_PIN_NOPULL);

	nrf_uarte_baudrate_set(UART_REG, NRF_UARTE_BAUDRATE_115200);
	nrf_uarte_txrx_pins_set(UART_REG, UART_TX_PIN, UART_RX_PIN);
	nrf_uarte_enable(UART_REG);
}

/* EasyDMA reads from RAM, so the text is copied to a RAM buffer first. */
static void uart_print(const char *s)
{
	static uint8_t txbuf[96];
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

	guard = 2000000;
	while (!nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_ENDTX) && --guard) {
	}
	nrf_uarte_task_trigger(UART_REG, NRF_UARTE_TASK_STOPTX);
	guard = 2000000;
	while (!nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_TXSTOPPED) && --guard) {
	}
}

static void uart_print_hex8(uint8_t v)
{
	static const char hex[] = "0123456789ABCDEF";
	char s[5] = { '0', 'x', hex[v >> 4], hex[v & 0x0F], '\0' };

	uart_print(s);
}

/* ============================ I2C (TWIM) ============================ */
static void i2c_init(void)
{
	/*
	 * I2C lines are open-drain: pulled low by a device, pulled high by a
	 * resistor. We enable the chip's internal pull-up as a fallback, but it is
	 * weak (~13 kOhm). Use external 4.7 kOhm pull-ups to VDD if the bus is
	 * unreliable (many sensor breakout boards already have them).
	 */
	nrf_gpio_cfg(I2C_SCL_PIN, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
		     NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
	nrf_gpio_cfg(I2C_SDA_PIN, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
		     NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);

	nrf_twim_pins_set(I2C_REG, I2C_SCL_PIN, I2C_SDA_PIN);
	nrf_twim_frequency_set(I2C_REG, I2C_FREQ);
	nrf_twim_enable(I2C_REG);
}

/* Clear old flags before every transfer. */
static void i2c_prepare(void)
{
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_STOPPED);
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_ERROR);
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_LASTRX);
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_LASTTX);
	(void)nrf_twim_errorsrc_get_and_clear(I2C_REG);
}

/* Wait for a started transfer. Returns 0 = OK, -1 = NACK/bus error, -2 = timeout. */
static int i2c_finish(void)
{
	uint32_t guard = 3000000;
	int rc = 0;

	while (--guard && !nrf_twim_event_check(I2C_REG, NRF_TWIM_EVENT_STOPPED) &&
	       !nrf_twim_event_check(I2C_REG, NRF_TWIM_EVENT_ERROR)) {
	}

	if (guard == 0) {
		rc = -2;
	} else if (nrf_twim_event_check(I2C_REG, NRF_TWIM_EVENT_ERROR)) {
		rc = -1;
	}

	if (rc != 0 || !nrf_twim_event_check(I2C_REG, NRF_TWIM_EVENT_STOPPED)) {
		/* Release the bus: resume, then send STOP, then wait for it. */
		nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_RESUME);
		nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_STOP);
		guard = 3000000;
		while (--guard && !nrf_twim_event_check(I2C_REG, NRF_TWIM_EVENT_STOPPED)) {
		}
	}

	(void)nrf_twim_errorsrc_get_and_clear(I2C_REG);
	return rc;
}

/* Is there a device at this 7-bit address? (reads one byte; ACK = present) */
static int i2c_probe(uint8_t addr)
{
	static uint8_t dummy;       /* must be in RAM for EasyDMA */

	i2c_prepare();
	nrf_twim_address_set(I2C_REG, addr);
	nrf_twim_shorts_set(I2C_REG, NRF_TWIM_SHORT_LASTRX_STOP_MASK);
	nrf_twim_rx_buffer_set(I2C_REG, &dummy, 1);
	nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_STARTRX);
	return i2c_finish();
}

/* Read one register: write the register number, repeated START, read 1 byte. */
static int i2c_reg_read(uint8_t addr, uint8_t reg, uint8_t *value)
{
	static uint8_t txb, rxb;    /* RAM buffers for EasyDMA */
	int rc;

	txb = reg;
	i2c_prepare();
	nrf_twim_address_set(I2C_REG, addr);
	nrf_twim_shorts_set(I2C_REG, NRF_TWIM_SHORT_LASTTX_STARTRX_MASK |
				      NRF_TWIM_SHORT_LASTRX_STOP_MASK);
	nrf_twim_tx_buffer_set(I2C_REG, &txb, 1);
	nrf_twim_rx_buffer_set(I2C_REG, &rxb, 1);
	nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_STARTTX);
	rc = i2c_finish();
	if (rc == 0) {
		*value = rxb;
	}
	return rc;
}

int main(void)
{
	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_pin_clear(LED0_PIN);

	uart_init();
	i2c_init();
	uart_print("\r\nI2C scanner (TWIM21, SCL=P1.11, SDA=P1.10, 100 kHz)\r\n");

	while (1) {
		int found = 0;

		uart_print("Scanning 0x08..0x77 ...\r\n");
		for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
			if (i2c_probe(addr) == 0) {
				uint8_t val;

				found++;
				uart_print("  device at ");
				uart_print_hex8(addr);
				if (i2c_reg_read(addr, READ_REG, &val) == 0) {
					uart_print("   reg ");
					uart_print_hex8(READ_REG);
					uart_print(" = ");
					uart_print_hex8(val);
				}
				uart_print("\r\n");
			}
		}

		if (found == 0) {
			uart_print("  no device answered - check wiring, pull-ups, voltage\r\n");
		} else {
			uart_print("  scan done\r\n");
		}

		nrf_gpio_pin_toggle(LED0_PIN);
		delay_ms(3000);
	}

	return 0;
}
