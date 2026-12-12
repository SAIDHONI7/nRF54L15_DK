/*
 * Bare Metal BMP280 temperature + pressure reader, nRF54L15 DK.
 * nrfx HAL only (no Zephyr kernel, no I2C driver, no floating point).
 *
 * Output on UART every second, e.g.:  T = 27.43 C   P = 1008.52 hPa
 *
 * ---------------------------------------------------------------------------
 * PINS / SETTINGS - EDIT HERE  (same as the I2C_SCAN project)
 * ---------------------------------------------------------------------------
 * I2C : TWIM21, SCL = P1.11, SDA = P1.10, 100 kHz   (verify on your DK)
 * UART: UARTE20, TX = P1.04, RX = P1.05, 115200 8N1 (DK "Serial Port 1")
 * LED0: P2.09 toggles each reading.
 * BMP280 address: tried 0x76 (SDO->GND) then 0x77 (SDO->VDD) automatically.
 */
#include <stdint.h>
#include <stddef.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_uarte.h>
#include <hal/nrf_twim.h>

/* ---- DEBUG LOGGING: 1 = verbose log on UART, 0 = only normal output ---- */
#define DEBUG_LOG    1

#define I2C_REG      NRF_TWIM21
#define I2C_SCL_PIN  NRF_GPIO_PIN_MAP(1, 11)
#define I2C_SDA_PIN  NRF_GPIO_PIN_MAP(1, 10)
#define I2C_FREQ     NRF_TWIM_FREQ_100K

#define UART_REG     NRF_UARTE20
#define UART_TX_PIN  NRF_GPIO_PIN_MAP(1, 4)
#define UART_RX_PIN  NRF_GPIO_PIN_MAP(1, 5)

#define LED0_PIN     NRF_GPIO_PIN_MAP(2, 9)

/* BMP280 registers */
#define BMP_REG_CALIB   0x88   /* 24 bytes of calibration data */
#define BMP_REG_ID      0xD0   /* 0x58 = BMP280, 0x60 = BME280 */
#define BMP_REG_RESET   0xE0   /* write 0xB6 to reset */
#define BMP_REG_CTRL    0xF4   /* osrs_t[7:5] osrs_p[4:2] mode[1:0] */
#define BMP_REG_CONFIG  0xF5   /* t_sb[7:5] filter[4:2] */
#define BMP_REG_DATA    0xF7   /* press msb,lsb,xlsb, temp msb,lsb,xlsb */

/* temp x2, pressure x16, normal mode */
#define BMP_CTRL_VALUE   ((2u << 5) | (5u << 2) | 3u)
/* standby 500 ms, IIR filter 4 */
#define BMP_CONFIG_VALUE ((4u << 5) | (2u << 2))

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
	nrf_gpio_pin_set(UART_TX_PIN);
	nrf_gpio_cfg_output(UART_TX_PIN);
	nrf_gpio_cfg_input(UART_RX_PIN, NRF_GPIO_PIN_NOPULL);
	nrf_uarte_baudrate_set(UART_REG, NRF_UARTE_BAUDRATE_115200);
	nrf_uarte_txrx_pins_set(UART_REG, UART_TX_PIN, UART_RX_PIN);
	nrf_uarte_enable(UART_REG);
}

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

/* Print an unsigned number. */
static void uart_print_u32(uint32_t v)
{
	char s[11];
	int i = 10;

	s[i] = '\0';
	do {
		s[--i] = (char)('0' + (v % 10));
		v /= 10;
	} while (v != 0 && i > 0);
	uart_print(&s[i]);
}

/* Print value/100 with 2 decimals (value is in hundredths, may be negative). */
static void uart_print_fixed2(int32_t v)
{
	uint32_t a;

	if (v < 0) {
		uart_print("-");
		a = (uint32_t)(-v);
	} else {
		a = (uint32_t)v;
	}
	uart_print_u32(a / 100);
	uart_print(".");
	if ((a % 100) < 10) {
		uart_print("0");
	}
	uart_print_u32(a % 100);
}

/* ============================ I2C (TWIM) ============================ */
/* Last TWIM ERRORSRC value (bit0 OVERRUN, bit1 ADDRESS NACK, bit2 DATA NACK). */
static uint32_t g_i2c_errsrc;
static uint32_t g_reads, g_errors;

static const char *i2c_rc_str(int rc)
{
	switch (rc) {
	case 0:  return "OK";
	case -1: return "ERROR (NACK / bus error)";
	case -2: return "TIMEOUT (bus stuck? no pull-ups? no power?)";
	case -3: return "BUFFER TOO BIG";
	default: return "UNKNOWN";
	}
}

#if DEBUG_LOG
#define DBG(s) uart_print(s)

static void dbg_i2c(const char *op, uint8_t addr, uint8_t reg, size_t len, int rc)
{
	uart_print("[I2C] ");
	uart_print(op);
	uart_print(" addr=");
	uart_print_hex8(addr);
	uart_print(" reg=");
	uart_print_hex8(reg);
	uart_print(" len=");
	uart_print_u32((uint32_t)len);
	uart_print(" -> ");
	uart_print(i2c_rc_str(rc));
	if (rc != 0) {
		uart_print("  errsrc=");
		uart_print_hex8((uint8_t)g_i2c_errsrc);
		if (g_i2c_errsrc & 0x2) {
			uart_print(" ADDRESS-NACK(no device answered this address)");
		}
		if (g_i2c_errsrc & 0x4) {
			uart_print(" DATA-NACK(device refused a data byte)");
		}
		if (g_i2c_errsrc & 0x1) {
			uart_print(" OVERRUN");
		}
	}
	uart_print("\r\n");
}
#else
#define DBG(s) do { } while (0)
#define dbg_i2c(op, addr, reg, len, rc) do { } while (0)
#endif

static void i2c_init(void)
{
	/* Open-drain + internal pull-up as a weak fallback. Use external
	 * 4.7 kOhm pull-ups (most BMP280 breakout boards already have them). */
	nrf_gpio_cfg(I2C_SCL_PIN, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
		     NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
	nrf_gpio_cfg(I2C_SDA_PIN, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
		     NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
	nrf_twim_pins_set(I2C_REG, I2C_SCL_PIN, I2C_SDA_PIN);
	nrf_twim_frequency_set(I2C_REG, I2C_FREQ);
	nrf_twim_enable(I2C_REG);
}

static void i2c_prepare(void)
{
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_STOPPED);
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_ERROR);
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_LASTRX);
	nrf_twim_event_clear(I2C_REG, NRF_TWIM_EVENT_LASTTX);
	(void)nrf_twim_errorsrc_get_and_clear(I2C_REG);
}

/* 0 = OK, -1 = NACK/bus error, -2 = timeout */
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
		nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_RESUME);
		nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_STOP);
		guard = 3000000;
		while (--guard && !nrf_twim_event_check(I2C_REG, NRF_TWIM_EVENT_STOPPED)) {
		}
	}
	g_i2c_errsrc = nrf_twim_errorsrc_get_and_clear(I2C_REG);
	return rc;
}

/* Write one register. */
static int i2c_reg_write(uint8_t addr, uint8_t reg, uint8_t value)
{
	static uint8_t txb[2];

	txb[0] = reg;
	txb[1] = value;
	i2c_prepare();
	nrf_twim_address_set(I2C_REG, addr);
	nrf_twim_shorts_set(I2C_REG, NRF_TWIM_SHORT_LASTTX_STOP_MASK);
	nrf_twim_tx_buffer_set(I2C_REG, txb, 2);
	nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_STARTTX);
	{
		int rc = i2c_finish();

		dbg_i2c("WRITE", addr, reg, 1, rc);
		return rc;
	}
}

/* Read len bytes starting at register reg (write reg, repeated START, read). */
static int i2c_reg_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
	static uint8_t txb;
	static uint8_t rxb[32];     /* RAM buffer for EasyDMA */
	int rc;

	if (len > sizeof(rxb)) {
		dbg_i2c("READ ", addr, reg, len, -3);
		return -3;
	}
	txb = reg;
	i2c_prepare();
	nrf_twim_address_set(I2C_REG, addr);
	nrf_twim_shorts_set(I2C_REG, NRF_TWIM_SHORT_LASTTX_STARTRX_MASK |
				      NRF_TWIM_SHORT_LASTRX_STOP_MASK);
	nrf_twim_tx_buffer_set(I2C_REG, &txb, 1);
	nrf_twim_rx_buffer_set(I2C_REG, rxb, len);
	nrf_twim_task_trigger(I2C_REG, NRF_TWIM_TASK_STARTTX);
	rc = i2c_finish();
	dbg_i2c("READ ", addr, reg, len, rc);
	if (rc == 0) {
		for (size_t i = 0; i < len; i++) {
			buf[i] = rxb[i];
		}
	}
	return rc;
}

/* ============================== BMP280 =============================== */
static uint16_t dig_T1; static int16_t dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static int32_t t_fine;
static uint8_t bmp_addr;

static uint16_t u16le(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int16_t  s16le(const uint8_t *p) { return (int16_t)u16le(p); }

/* Integer compensation formulas from the Bosch BMP280 datasheet.
 * Returns temperature in 0.01 degC. Must be called before comp_P(). */
static int32_t comp_T(int32_t adc_T)
{
	int32_t var1, var2;

	var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
	var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) *
		  ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
	t_fine = var1 + var2;
	return (t_fine * 5 + 128) >> 8;
}

/* Returns pressure in Pa. */
static uint32_t comp_P(int32_t adc_P)
{
	int32_t var1, var2;
	uint32_t p;

	var1 = (((int32_t)t_fine) >> 1) - (int32_t)64000;
	var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((int32_t)dig_P6);
	var2 = var2 + ((var1 * ((int32_t)dig_P5)) << 1);
	var2 = (var2 >> 2) + (((int32_t)dig_P4) << 16);
	var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
		((((int32_t)dig_P2) * var1) >> 1)) >> 18;
	var1 = ((((32768 + var1)) * ((int32_t)dig_P1)) >> 15);
	if (var1 == 0) {
		return 0;
	}
	p = (((uint32_t)(((int32_t)1048576) - adc_P) - (var2 >> 12))) * 3125;
	if (p < 0x80000000u) {
		p = (p << 1) / ((uint32_t)var1);
	} else {
		p = (p / (uint32_t)var1) * 2;
	}
	var1 = (((int32_t)dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
	var2 = (((int32_t)(p >> 2)) * ((int32_t)dig_P8)) >> 13;
	p = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));
	return p;
}

/* Find the sensor, load calibration, start measuring. 0 = OK. */
static int bmp280_init(void)
{
	static const uint8_t addrs[2] = { 0x76, 0x77 };
	uint8_t id = 0, c[24];

	bmp_addr = 0;
	for (int i = 0; i < 2; i++) {
		if (i2c_reg_read(addrs[i], BMP_REG_ID, &id, 1) == 0) {
			bmp_addr = addrs[i];
			break;
		}
	}
	DBG("[BMP] probing 0x76 then 0x77 (read chip ID reg 0xD0)\r\n");
	if (bmp_addr == 0) {
		uart_print("BMP280 not found at 0x76 or 0x77 - check wiring/pull-ups/voltage\r\n");
		return -1;
	}

	uart_print("Found device at ");
	uart_print_hex8(bmp_addr);
	uart_print(", chip ID ");
	uart_print_hex8(id);
	if (id == 0x58) {
		uart_print(" (BMP280)\r\n");
	} else if (id == 0x60) {
		uart_print(" (BME280: temp/pressure work, humidity not read here)\r\n");
	} else if (id == 0x56 || id == 0x57) {
		uart_print(" (early BMP280 sample)\r\n");
	} else {
		uart_print(" (unexpected ID)\r\n");
	}

	(void)i2c_reg_write(bmp_addr, BMP_REG_RESET, 0xB6);
	delay_ms(10);

	if (i2c_reg_read(bmp_addr, BMP_REG_CALIB, c, 24) != 0) {
		uart_print("Calibration read failed\r\n");
		return -2;
	}
#if DEBUG_LOG
	uart_print("[BMP] calibration bytes:");
	for (int i = 0; i < 24; i++) {
		uart_print(" ");
		uart_print_hex8(c[i]);
	}
	uart_print("\r\n");
	if (u16le(&c[0]) == 0 || u16le(&c[0]) == 0xFFFF) {
		uart_print("[BMP] WARNING: calibration looks empty/invalid\r\n");
	}
#endif
	dig_T1 = u16le(&c[0]);  dig_T2 = s16le(&c[2]);  dig_T3 = s16le(&c[4]);
	dig_P1 = u16le(&c[6]);  dig_P2 = s16le(&c[8]);  dig_P3 = s16le(&c[10]);
	dig_P4 = s16le(&c[12]); dig_P5 = s16le(&c[14]); dig_P6 = s16le(&c[16]);
	dig_P7 = s16le(&c[18]); dig_P8 = s16le(&c[20]); dig_P9 = s16le(&c[22]);

	if (i2c_reg_write(bmp_addr, BMP_REG_CONFIG, BMP_CONFIG_VALUE) != 0 ||
	    i2c_reg_write(bmp_addr, BMP_REG_CTRL, BMP_CTRL_VALUE) != 0) {
		uart_print("Configuration write failed\r\n");
		return -3;
	}
#if DEBUG_LOG
	{
		uint8_t rb = 0;

		if (i2c_reg_read(bmp_addr, BMP_REG_CTRL, &rb, 1) == 0) {
			uart_print("[BMP] ctrl_meas readback=");
			uart_print_hex8(rb);
			uart_print(rb == BMP_CTRL_VALUE ? " (matches, sensor is measuring)\r\n"
							 : " (MISMATCH with what was written!)\r\n");
		}
	}
#endif
	return 0;
}

int main(void)
{
	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_pin_clear(LED0_PIN);

	uart_init();
	i2c_init();
	uart_print("\r\nBMP280 (TWIM21, SCL=P1.11, SDA=P1.10)\r\n");

	/* Keep trying until the sensor is found. */
	while (bmp280_init() != 0) {
		delay_ms(2000);
	}
	delay_ms(100);   /* first conversion */

	while (1) {
		uint8_t d[6];

		if (i2c_reg_read(bmp_addr, BMP_REG_DATA, d, 6) == 0) {
			int32_t adc_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
			int32_t adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
#if DEBUG_LOG
			uart_print("[RAW] ");
			for (int i = 0; i < 6; i++) {
				uart_print_hex8(d[i]);
				uart_print(" ");
			}
			uart_print(" adc_P=");
			uart_print_u32((uint32_t)adc_P);
			uart_print(" adc_T=");
			uart_print_u32((uint32_t)adc_T);
			uart_print("\r\n");
			if (adc_P == 0x80000 || adc_T == 0x80000) {
				uart_print("[BMP] WARNING: 0x80000 = measurement skipped/not ready yet\r\n");
			}
#endif
			int32_t temp = comp_T(adc_T);          /* 0.01 degC */
			uint32_t pa  = comp_P(adc_P);          /* Pa */

			uart_print("T = ");
			uart_print_fixed2(temp);
			uart_print(" C   P = ");
			uart_print_fixed2((int32_t)pa);        /* Pa/100 = hPa, 2 decimals */
			uart_print(" hPa\r\n");
			g_reads++;
		} else {
			uart_print("read error\r\n");
			g_errors++;
		}
#if DEBUG_LOG
		uart_print("[STAT] ok=");
		uart_print_u32(g_reads);
		uart_print(" errors=");
		uart_print_u32(g_errors);
		uart_print("\r\n");
#endif

		nrf_gpio_pin_toggle(LED0_PIN);
		delay_ms(1000);
	}
	return 0;
}
