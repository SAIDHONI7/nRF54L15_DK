/*
 * Bare Metal project 1: CLOCK / STOPWATCH / TIMER on the 3.5" SPI TFT, controlled by the
 * four DK buttons. nrfx HAL only: no Zephyr kernel, no SPI/GPIO driver.
 *
 * Buttons (active low, internal pull-up):  B0 = P1.13   B1 = P1.09   B2 = P1.08   B3 = P0.04
 *   B0 always switches screen: CLOCK -> STOPWATCH -> TIMER -> CLOCK
 *   CLOCK     : B1 hour +1     B2 minute +1    B3 seconds back to 00
 *   STOPWATCH : B1 start/stop  B2 lap          B3 reset
 *   TIMER     : B1 start/stop  B2 +1 minute    B3 clear
 * Time base: SysTick counts CPU cycles (CPU_HZ below). LED0 blinks as a heartbeat.
 *
 * Display wires (unchanged): DC P2.08, CS P2.06, RST P2.10, SCK P1.11, MOSI P1.12, +5V, GND.
 * Remove the touch wires: display pin 21 (MISO) off P1.09 (that is Button 1!), pin 26 (T_CS) to 3.3 V.
 * Debug log on UART (UARTE20, P1.04/P1.05, 115200 8N1).
 */
#pragma GCC diagnostic ignored "-Wunused-function"
#include <stdint.h>
#include <stddef.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_uarte.h>
#include <hal/nrf_spim.h>
#if defined(__has_include)
#if __has_include(<nrf.h>)
#include <nrf.h>      /* CMSIS: SysTick */
#endif
#endif

/* ---- SPI settings ---- */
#define SPI_REG       NRF_SPIM22
#define SPI_SCK_PIN   NRF_GPIO_PIN_MAP(1, 11)
#define SPI_MOSI_PIN  NRF_GPIO_PIN_MAP(1, 12)
#define SPI_FREQ      8000000UL   /* SCK in Hz (prescaler = base clock / this) */

/* ---- LCD control pins (plain GPIO) ---- */
#define LCD_CS_PIN    NRF_GPIO_PIN_MAP(2, 6)
#define LCD_RS_PIN    NRF_GPIO_PIN_MAP(2, 8)
#define LCD_RST_PIN   NRF_GPIO_PIN_MAP(2, 10)

/* ---- Display settings ---- */
#define LCD_ROTATION  0   /* 0,1 = landscape 480x320; 2,3 = portrait 320x480 */
#define LCD_BGR       1   /* set 0 if red and blue are swapped */

/* ---- OPTIONS ---- */
#define SPI_BITBANG   1   /* 1 = software SPI (known to work). 0 = hardware SPIM22 at 8 MHz: faster, try it later */
#define CPU_HZ        128000000UL   /* CPU clock, used by the SysTick time base; adjust if the clock runs fast/slow */

/* ---- UART (debug log) ---- */
#define UART_REG      NRF_UARTE20
#define UART_TX_PIN   NRF_GPIO_PIN_MAP(1, 4)
#define UART_RX_PIN   NRF_GPIO_PIN_MAP(1, 5)

#define LED0_PIN      NRF_GPIO_PIN_MAP(2, 9)

/* RGB565 colours */
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
#define C_BLACK   RGB565(0, 0, 0)
#define C_WHITE   RGB565(255, 255, 255)
#define C_RED     RGB565(255, 0, 0)
#define C_GREEN   RGB565(0, 255, 0)
#define C_BLUE    RGB565(0, 0, 255)
#define C_YELLOW  RGB565(255, 255, 0)
#define C_CYAN    RGB565(0, 255, 255)
#define C_MAGENTA RGB565(255, 0, 255)
#define C_ORANGE  RGB565(255, 128, 0)
#define C_GREY    RGB565(128, 128, 128)
#define C_NAVY    RGB565(0, 0, 96)

static void delay_ms(uint32_t ms)
{
	while (ms--) {
		for (volatile uint32_t i = 0; i < 8000; i++) {
			__asm volatile("nop");
		}
	}
}

/* ======================= time base (SysTick, free running) ======================= */
/*
 * SysTick counts down CPU cycles from 0xFFFFFF (24 bit = 131 ms at 128 MHz).
 * tick_poll() adds the cycles elapsed since the last call, so it must be called at
 * least every ~100 ms. The main loop does, and lcd_fill_rect() does while it draws.
 */
#define CYC_PER_MS    (CPU_HZ / 1000UL)
static uint32_t g_st_last, g_st_sub, g_ms;

static void timebase_init(void)
{
	SysTick->LOAD = 0x00FFFFFFUL;
	SysTick->VAL = 0;
	SysTick->CTRL = 5UL;                           /* enable, CPU clock, no interrupt */
	g_st_last = SysTick->VAL & 0x00FFFFFFUL;
}

static void tick_poll(void)
{
	uint32_t v = SysTick->VAL & 0x00FFFFFFUL;

	g_st_sub += (g_st_last - v) & 0x00FFFFFFUL;
	g_st_last = v;
	while (g_st_sub >= CYC_PER_MS) {
		g_st_sub -= CYC_PER_MS;
		g_ms++;
	}
}

static uint32_t millis(void)
{
	tick_poll();
	return g_ms;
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

static void uart_send(const char *s, size_t n)
{
	static uint8_t txbuf[96];
	size_t len = 0;
	uint32_t guard;

	while (len < n && len < sizeof(txbuf)) {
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
	for (volatile int w = 0; w < 30000; w++) {       /* let the last byte finish shifting out */
		__asm volatile("nop");
	}
	nrf_uarte_task_trigger(UART_REG, NRF_UARTE_TASK_STOPTX);
	guard = 2000000;
	while (!nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_TXSTOPPED) && --guard) {
	}
}

/* Sends any length (in 96-byte pieces), so long messages are no longer cut off. */
static void uart_print(const char *s)
{
	while (*s) {
		size_t n = 0;

		while (s[n] != '\0' && n < 90) {
			n++;
		}
		uart_send(s, n);
		s += n;
	}
}

/* Unsigned number to text, right-aligned in 'width' characters (0 = no padding). */
static void u32_to_str(uint32_t v, char *out, int width)
{
	char tmp[11];
	int n = 0, i = 0;

	do {
		tmp[n++] = (char)('0' + (v % 10));
		v /= 10;
	} while (v != 0 && n < 10);
	while (width > n && width < 11) {
		out[i++] = ' ';
		width--;
	}
	while (n > 0) {
		out[i++] = tmp[--n];
	}
	out[i] = '\0';
}

/* ============================ SPI (SPIM or bit-bang) ============================ */
static uint32_t g_spi_errors;

#if SPI_BITBANG
/* Software SPI, mode 0, MSB first, same pins as the SPIM version (about 1-2 MHz). */
static void spi_init(void)
{
	nrf_gpio_pin_clear(SPI_SCK_PIN);
	nrf_gpio_cfg_output(SPI_SCK_PIN);
	nrf_gpio_pin_clear(SPI_MOSI_PIN);
	nrf_gpio_cfg_output(SPI_MOSI_PIN);
}

static int spi_tx(const uint8_t *buf, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		uint8_t b = buf[i];

		for (int k = 0; k < 8; k++) {
			if (b & 0x80) {
				nrf_gpio_pin_set(SPI_MOSI_PIN);
			} else {
				nrf_gpio_pin_clear(SPI_MOSI_PIN);
			}
			nrf_gpio_pin_set(SPI_SCK_PIN);       /* data is sampled on this rising edge */
			nrf_gpio_pin_clear(SPI_SCK_PIN);
			b <<= 1;
		}
	}
	return 0;
}
#else
static uint8_t spi_dummy;          /* RX buffer (length 0), must be in RAM */

static void spi_init(void)
{
	nrf_gpio_pin_clear(SPI_SCK_PIN);                 /* mode 0: clock idles low */
	nrf_gpio_cfg_output(SPI_SCK_PIN);
	nrf_gpio_cfg_output(SPI_MOSI_PIN);

	nrf_spim_pins_set(SPI_REG, SPI_SCK_PIN, SPI_MOSI_PIN, NRF_SPIM_PIN_NOT_CONNECTED);
	nrf_spim_configure(SPI_REG, NRF_SPIM_MODE_0, NRF_SPIM_BIT_ORDER_MSB_FIRST);
	nrf_spim_prescaler_set(SPI_REG, NRF_SPIM_PRESCALER_CALCULATE(SPI_REG, SPI_FREQ));
	nrf_spim_enable(SPI_REG);
}

/* Send len bytes (buffer MUST be in RAM). 0 = OK, -1 = timeout. */
static int spi_tx(const uint8_t *buf, size_t len)
{
	uint32_t guard = 2000000;

	nrf_spim_event_clear(SPI_REG, NRF_SPIM_EVENT_END);
	nrf_spim_tx_buffer_set(SPI_REG, buf, len);
	nrf_spim_rx_buffer_set(SPI_REG, &spi_dummy, 0);
	nrf_spim_task_trigger(SPI_REG, NRF_SPIM_TASK_START);
	while (!nrf_spim_event_check(SPI_REG, NRF_SPIM_EVENT_END) && --guard) {
	}
	if (guard == 0) {
		g_spi_errors++;
		return -1;
	}
	for (volatile int i = 0; i < 20; i++) {       /* let the last clock finish */
		__asm volatile("nop");
	}
	return 0;
}
#endif

/* ======================= LCD low level (16-bit bus) ======================= */
/*
 * The module converts SPI to a 16-bit parallel bus, so every command and
 * every parameter byte is sent as a 16-bit word (high byte 0x00). Pixel data
 * is sent unpadded: 2 bytes per pixel, high byte first (RGB565).
 */
static uint8_t cmdbuf[2];
static uint8_t parbuf[64];
static uint8_t pixbuf[512];        /* 256 pixels */
static uint8_t chbuf[6144];        /* one character cell, up to scale 8 */

static uint16_t g_w = 480, g_h = 320;

static void lcd_cmd(uint8_t c)
{
	cmdbuf[0] = 0x00;
	cmdbuf[1] = c;
	nrf_gpio_pin_clear(LCD_CS_PIN);
	nrf_gpio_pin_clear(LCD_RS_PIN);                /* RS low = command */
	spi_tx(cmdbuf, 2);
	nrf_gpio_pin_set(LCD_CS_PIN);
}

static void lcd_data(const uint8_t *p, size_t n)
{
	if (n > sizeof(parbuf) / 2) {
		n = sizeof(parbuf) / 2;
	}
	for (size_t i = 0; i < n; i++) {
		parbuf[2 * i] = 0x00;
		parbuf[2 * i + 1] = p[i];
	}
	nrf_gpio_pin_clear(LCD_CS_PIN);
	nrf_gpio_pin_set(LCD_RS_PIN);                  /* RS high = data */
	spi_tx(parbuf, 2 * n);
	nrf_gpio_pin_set(LCD_CS_PIN);
}

static void lcd_cmd_data(uint8_t c, const uint8_t *p, size_t n)
{
	lcd_cmd(c);
	if (n) {
		lcd_data(p, n);
	}
}

static void lcd_pixels_begin(void)
{
	nrf_gpio_pin_clear(LCD_CS_PIN);
	nrf_gpio_pin_set(LCD_RS_PIN);
}

static void lcd_pixels_end(void)
{
	nrf_gpio_pin_set(LCD_CS_PIN);
}

/* Select the rectangle that following pixel data fills (left->right, top->bottom). */
static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
	uint8_t a[4];

	a[0] = (uint8_t)(x0 >> 8); a[1] = (uint8_t)x0; a[2] = (uint8_t)(x1 >> 8); a[3] = (uint8_t)x1;
	lcd_cmd_data(0x2A, a, 4);                      /* column address set */
	a[0] = (uint8_t)(y0 >> 8); a[1] = (uint8_t)y0; a[2] = (uint8_t)(y1 >> 8); a[3] = (uint8_t)y1;
	lcd_cmd_data(0x2B, a, 4);                      /* page (row) address set */
	lcd_cmd(0x2C);                                 /* memory write: pixel data follows */
}

/* ============================ LCD drawing API ============================ */
static void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
	uint32_t total, n;

	if (x < 0) { w += x; x = 0; }
	if (y < 0) { h += y; y = 0; }
	if (x + w > g_w) { w = g_w - x; }
	if (y + h > g_h) { h = g_h - y; }
	if (w <= 0 || h <= 0) {
		return;
	}
	for (size_t i = 0; i < sizeof(pixbuf); i += 2) {
		pixbuf[i] = (uint8_t)(color >> 8);
		pixbuf[i + 1] = (uint8_t)color;
	}
	lcd_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
	total = (uint32_t)w * (uint32_t)h;
	lcd_pixels_begin();
	while (total) {
		n = total > 256 ? 256 : total;
		spi_tx(pixbuf, n * 2);
		tick_poll();
		total -= n;
	}
	lcd_pixels_end();
}

static void lcd_fill_screen(uint16_t color)
{
	lcd_fill_rect(0, 0, g_w, g_h, color);
}

static void lcd_draw_pixel(int x, int y, uint16_t color)
{
	if (x < 0 || y < 0 || x >= g_w || y >= g_h) {
		return;
	}
	pixbuf[0] = (uint8_t)(color >> 8);
	pixbuf[1] = (uint8_t)color;
	lcd_set_window((uint16_t)x, (uint16_t)y, (uint16_t)x, (uint16_t)y);
	lcd_pixels_begin();
	spi_tx(pixbuf, 2);
	lcd_pixels_end();
}

static void lcd_draw_hline(int x, int y, int w, uint16_t c) { lcd_fill_rect(x, y, w, 1, c); }
static void lcd_draw_vline(int x, int y, int h, uint16_t c) { lcd_fill_rect(x, y, 1, h, c); }

static void lcd_draw_rect(int x, int y, int w, int h, uint16_t c)
{
	lcd_draw_hline(x, y, w, c);
	lcd_draw_hline(x, y + h - 1, w, c);
	lcd_draw_vline(x, y, h, c);
	lcd_draw_vline(x + w - 1, y, h, c);
}

static void lcd_draw_line(int x0, int y0, int x1, int y1, uint16_t c)
{
	int dx = x1 > x0 ? x1 - x0 : x0 - x1;
	int dy = y1 > y0 ? y0 - y1 : y1 - y0;       /* negative */
	int sx = x0 < x1 ? 1 : -1;
	int sy = y0 < y1 ? 1 : -1;
	int err = dx + dy;

	if (y0 == y1) {
		lcd_draw_hline(x0 < x1 ? x0 : x1, y0, dx + 1, c);
		return;
	}
	if (x0 == x1) {
		lcd_draw_vline(x0, y0 < y1 ? y0 : y1, -dy + 1, c);
		return;
	}
	for (;;) {
		lcd_draw_pixel(x0, y0, c);
		if (x0 == x1 && y0 == y1) {
			break;
		}
		int e2 = 2 * err;
		if (e2 >= dy) { err += dy; x0 += sx; }
		if (e2 <= dx) { err += dx; y0 += sy; }
	}
}

static void lcd_draw_circle(int cx, int cy, int r, uint16_t c)
{
	int x = r, y = 0, err = 1 - r;

	while (x >= y) {
		lcd_draw_pixel(cx + x, cy + y, c); lcd_draw_pixel(cx - x, cy + y, c);
		lcd_draw_pixel(cx + x, cy - y, c); lcd_draw_pixel(cx - x, cy - y, c);
		lcd_draw_pixel(cx + y, cy + x, c); lcd_draw_pixel(cx - y, cy + x, c);
		lcd_draw_pixel(cx + y, cy - x, c); lcd_draw_pixel(cx - y, cy - x, c);
		y++;
		if (err < 0) {
			err += 2 * y + 1;
		} else {
			x--;
			err += 2 * (y - x) + 1;
		}
	}
}

static void lcd_fill_circle(int cx, int cy, int r, uint16_t c)
{
	for (int y = -r; y <= r; y++) {
		int dx = 0;

		while ((dx + 1) * (dx + 1) + y * y <= r * r) {
			dx++;
		}
		lcd_fill_rect(cx - dx, cy + y, 2 * dx + 1, 1, c);
	}
}

/* Classic 5x7 font, ASCII 0x20..0x7E, 5 columns per glyph, bit0 = top row. */
static const uint8_t font5x7[95][5] = {
	{0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
	{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
	{0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
	{0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
	{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
	{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
	{0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
	{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
	{0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
	{0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
	{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
	{0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
	{0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
	{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
	{0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
	{0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
	{0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
	{0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
	{0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
	{0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
	{0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
	{0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
	{0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
	{0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x10,0x08,0x08,0x10,0x08}
};

/* One character cell is (6*scale) x (8*scale) pixels (glyph + 1 column/row gap). */
static void lcd_draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale)
{
	int w, h, idx;
	size_t k = 0;

	if (scale < 1) { scale = 1; }
	if (scale > 8) { scale = 8; }
	if (ch < 0x20 || ch > 0x7E) {
		ch = '?';
	}
	idx = ch - 0x20;
	w = 6 * scale;
	h = 8 * scale;
	if (x < 0 || y < 0 || x + w > g_w || y + h > g_h) {
		return;
	}
	for (int r = 0; r < h; r++) {
		int fr = r / scale;

		for (int q = 0; q < w; q++) {
			int fc = q / scale;
			int on = (fc < 5 && fr < 7) && ((font5x7[idx][fc] >> fr) & 1);
			uint16_t c = on ? fg : bg;

			chbuf[k++] = (uint8_t)(c >> 8);
			chbuf[k++] = (uint8_t)c;
		}
	}
	lcd_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
	lcd_pixels_begin();
	spi_tx(chbuf, k);
	lcd_pixels_end();
}

/* Returns the x position after the last character. */
static int lcd_draw_string(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale)
{
	while (*s) {
		lcd_draw_char(x, y, *s++, fg, bg, scale);
		x += 6 * scale;
	}
	return x;
}

static void lcd_draw_uint(int x, int y, uint32_t v, int width, uint16_t fg, uint16_t bg, int scale)
{
	char t[12];

	u32_to_str(v, t, width);
	lcd_draw_string(x, y, t, fg, bg, scale);
}

/* ============================ LCD control ============================ */
static void lcd_set_rotation(int rot)
{
	static const uint8_t madctl[4] = { 0xE8, 0x28, 0x88, 0x48 };
	uint8_t m = madctl[rot & 3];

	if (!LCD_BGR) {
		m &= (uint8_t)~0x08;
	}
	lcd_cmd_data(0x36, &m, 1);                     /* memory access control */
	if ((rot & 3) < 2) { g_w = 480; g_h = 320; } else { g_w = 320; g_h = 480; }
}

__attribute__((unused)) static void lcd_invert(int on)   { lcd_cmd(on ? 0x21 : 0x20); }
__attribute__((unused)) static void lcd_display(int on)  { lcd_cmd(on ? 0x29 : 0x28); }
__attribute__((unused)) static void lcd_sleep(int in)    { lcd_cmd(in ? 0x10 : 0x11); delay_ms(120 * 4); }

/* The busy-wait delay is approximate (CPU runs at 128 MHz), so waits are multiplied. */
#define LCD_WAIT(ms) delay_ms((ms) * 4)

static void lcd_init(void)
{
	static const uint8_t pgamma[15] = { 0x0F,0x1F,0x1C,0x0C,0x0F,0x08,0x48,0x98,0x37,0x0A,0x13,0x04,0x11,0x0D,0x00 };
	static const uint8_t ngamma[15] = { 0x0F,0x32,0x2E,0x0B,0x0D,0x05,0x47,0x75,0x37,0x06,0x10,0x03,0x24,0x20,0x00 };
	uint8_t p[4];

	nrf_gpio_pin_set(LCD_CS_PIN);   nrf_gpio_cfg_output(LCD_CS_PIN);
	nrf_gpio_pin_set(LCD_RS_PIN);   nrf_gpio_cfg_output(LCD_RS_PIN);
	nrf_gpio_pin_set(LCD_RST_PIN);  nrf_gpio_cfg_output(LCD_RST_PIN);

	/* Hardware reset */
	nrf_gpio_pin_clear(LCD_RST_PIN);
	LCD_WAIT(20);
	nrf_gpio_pin_set(LCD_RST_PIN);
	LCD_WAIT(150);

	lcd_cmd(0xB0);                                  /* interface mode control */
	lcd_cmd(0x11);                                  /* sleep out */
	LCD_WAIT(250);
	p[0] = 0x55;                lcd_cmd_data(0x3A, p, 1);   /* pixel format: 16 bit */
	p[0] = 0x44;                lcd_cmd_data(0xC2, p, 1);   /* power control 3 */
	p[0] = p[1] = p[2] = p[3] = 0x00;
	lcd_cmd_data(0xC5, p, 4);                       /* VCOM control */
	lcd_cmd_data(0xE0, pgamma, 15);                 /* positive gamma */
	lcd_cmd_data(0xE1, ngamma, 15);                 /* negative gamma */
	lcd_cmd_data(0xE2, ngamma, 15);                 /* digital gamma */
	lcd_cmd(0x29);                                  /* display on */
	LCD_WAIT(100);
	lcd_set_rotation(LCD_ROTATION);
}

/* ================================ buttons ================================ */
static const uint32_t btn_pin[4] = {
	NRF_GPIO_PIN_MAP(1, 13), NRF_GPIO_PIN_MAP(1, 9), NRF_GPIO_PIN_MAP(1, 8), NRF_GPIO_PIN_MAP(0, 4)
};
static uint8_t btn_state[4];                       /* debounced: 1 = released, 0 = pressed */
static uint8_t btn_raw[4];                         /* live pin level, no debounce */
static uint32_t btn_t[4];

static void buttons_init(void)
{
	for (int i = 0; i < 4; i++) {
		nrf_gpio_cfg_input(btn_pin[i], NRF_GPIO_PIN_PULLUP);
		btn_state[i] = 1;
		btn_t[i] = 0;
	}
}

/* Returns a bit mask of buttons that were newly pressed (bit0 = B0 ... bit3 = B3). 40 ms debounce. */
static uint32_t buttons_poll(uint32_t now)
{
	uint32_t ev = 0;

	for (int i = 0; i < 4; i++) {
		uint8_t v = nrf_gpio_pin_read(btn_pin[i]) ? 1 : 0;

		btn_raw[i] = v;
		if (v != btn_state[i] && (now - btn_t[i]) >= 40) {
			btn_state[i] = v;
			btn_t[i] = now;
			if (!v) {
				ev |= 1u << i;
			}
		}
	}
	return ev;
}

/* ================================ text fields ================================ */
/* A field remembers what it shows and redraws only the characters that changed. */
typedef struct { char prev[16]; uint16_t col; } field_t;

static void field_reset(field_t *f)
{
	for (int i = 0; i < 16; i++) {
		f->prev[i] = 0;
	}
	f->col = 0;
}

static void field_draw(field_t *f, int x, int y, const char *s, uint16_t fg, int scale)
{
	if (f->col != fg) {
		for (int i = 0; i < 16; i++) {
			f->prev[i] = 0;
		}
		f->col = fg;
	}
	for (int i = 0; s[i] != '\0' && i < 15; i++) {
		if (s[i] != f->prev[i]) {
			lcd_draw_char(x + i * 6 * scale, y, s[i], fg, C_BLACK, scale);
			f->prev[i] = s[i];
		}
	}
}

static void put2(char *o, uint32_t v)
{
	o[0] = (char)('0' + (v / 10) % 10);
	o[1] = (char)('0' + v % 10);
}

static void fmt_hms(char *o, uint32_t s)           /* HH:MM:SS */
{
	put2(o, s / 3600); o[2] = ':'; put2(o + 3, (s / 60) % 60); o[5] = ':'; put2(o + 6, s % 60); o[8] = '\0';
}

static void fmt_msc(char *o, uint32_t ms)          /* MM:SS.cc (minutes capped at 99) */
{
	uint32_t m = ms / 60000;

	if (m > 99) { m = 99; }
	put2(o, m); o[2] = ':'; put2(o + 3, (ms / 1000) % 60); o[5] = '.'; put2(o + 6, (ms / 10) % 100); o[8] = '\0';
}

/* ================================ app ================================ */
#define SCR_COUNT 3
#define TIME_X    48          /* 8 characters at scale 8 = 384 px, centred on 480 */
#define TIME_Y    90

static field_t f_time, f_state, f_lap;
static uint8_t btn_shown[4] = { 2, 2, 2, 2 };      /* what the on-screen button squares show (2 = redraw) */

/* Four squares bottom right: grey = released, red = pressed. Square 0..3 = B0..B3. */
static void buttons_show(void)
{
	char l[22] = "BTN raw B0..B3: 0000\r\n";
	int changed = 0;

	for (int i = 0; i < 4; i++) {
		if (btn_raw[i] != btn_shown[i]) {
			if (btn_shown[i] != 2) { changed = 1; }
			btn_shown[i] = btn_raw[i];
			lcd_fill_rect(330 + i * 36, 296, 26, 18, btn_raw[i] ? C_GREY : C_RED);
		}
		l[15 + i] = btn_raw[i] ? '1' : '0';
	}
	if (changed) {
		uart_print(l);
	}
}

static void draw_screen(int scr)
{
	static const char *const title[SCR_COUNT] = { "CLOCK", "STOPWATCH", "TIMER" };
	static const char *const hint1[SCR_COUNT] = { "B0 Next   B1 Hour+   B2 Min+", "B0 Next   B1 Start/Stop", "B0 Next   B1 Start/Stop" };
	static const char *const hint2[SCR_COUNT] = { "B3 Seconds to 00", "B2 Lap   B3 Reset", "B2 +1 min   B3 Clear" };

	lcd_fill_screen(C_BLACK);
	lcd_fill_rect(0, 0, g_w, 34, C_NAVY);
	lcd_draw_string(10, 9, title[scr], C_WHITE, C_NAVY, 2);
	for (int i = 0; i < SCR_COUNT; i++) {
		lcd_fill_rect(400 + i * 24, 11, 14, 14, i == scr ? C_YELLOW : C_GREY);
	}
	lcd_draw_string(10, 262, hint1[scr], C_GREY, C_BLACK, 2);
	lcd_draw_string(10, 286, hint2[scr], C_GREY, C_BLACK, 2);
	field_reset(&f_time);
	field_reset(&f_state);
	field_reset(&f_lap);
	for (int i = 0; i < 4; i++) {
		btn_shown[i] = 2;
		lcd_draw_char(335 + i * 36, 282, (char)('0' + i), C_WHITE, C_BLACK, 1);
	}
}

/* ---- clock ---- */
static int32_t clk_off;                            /* seconds added to the uptime */

static uint32_t clock_seconds(uint32_t now)
{
	int32_t cur = (int32_t)((now / 1000) % 86400) + clk_off;

	cur %= 86400;
	if (cur < 0) { cur += 86400; }
	return (uint32_t)cur;
}

/* ---- stopwatch ---- */
static int sw_run, sw_lap_valid;
static uint32_t sw_acc, sw_start, sw_lap;

static uint32_t sw_elapsed(uint32_t now) { return sw_acc + (sw_run ? now - sw_start : 0); }

/* ---- countdown timer ---- */
static int tm_run, tm_done;
static uint32_t tm_rem, tm_end;                    /* tm_rem when stopped, tm_end (ms clock) when running */

static void log_event(const char *what, uint32_t v)
{
	char n[12];

	u32_to_str(v, n, 0);
	uart_print(what);
	uart_print(n);
	uart_print("\r\n");
}

int main(void)
{
	int scr = 0;
	uint32_t led_t = 0;
	char buf[16];

	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_pin_clear(LED0_PIN);

	uart_init();
	uart_print("\r\nClock / Stopwatch / Timer on the TFT\r\n");

	nrf_gpio_pin_set(LCD_CS_PIN);
	nrf_gpio_cfg_output(LCD_CS_PIN);
	spi_init();
	timebase_init();
	{
		uint32_t a = SysTick->VAL, b = SysTick->VAL;

		uart_print(a != b ? "SysTick counting OK\r\n" : "WARNING: SysTick is not counting, time will not advance\r\n");
	}
	buttons_init();

	lcd_init();
	draw_screen(scr);
	uart_print("Ready. B0 = next screen\r\n");

	while (1) {
		uint32_t now = millis();
		uint32_t ev = buttons_poll(now);
		buttons_show();

		if (ev & 1u) {                               /* B0: next screen */
			scr = (scr + 1) % SCR_COUNT;
			draw_screen(scr);
			log_event("screen ", (uint32_t)scr);
			ev = 0;
		}

		if (scr == 0) {                              /* ---------- CLOCK ---------- */
			if (ev & 2u) { clk_off += 3600; log_event("hour+ ", 1); }
			if (ev & 4u) { clk_off += 60; log_event("min+ ", 1); }
			if (ev & 8u) { clk_off -= (int32_t)(clock_seconds(now) % 60); log_event("sec00 ", 0); }
			fmt_hms(buf, clock_seconds(now));
			field_draw(&f_time, TIME_X, TIME_Y, buf, C_WHITE, 8);
		} else if (scr == 1) {                       /* ---------- STOPWATCH ---------- */
			if (ev & 2u) {
				if (sw_run) { sw_acc += now - sw_start; sw_run = 0; } else { sw_start = now; sw_run = 1; }
				log_event("stopwatch run ", (uint32_t)sw_run);
			}
			if ((ev & 4u) && sw_run) { sw_lap = sw_elapsed(now); sw_lap_valid = 1; log_event("lap ms ", sw_lap); }
			if (ev & 8u) { sw_run = 0; sw_acc = 0; sw_lap_valid = 0; log_event("reset ", 0); }
			fmt_msc(buf, sw_elapsed(now));
			field_draw(&f_time, TIME_X, TIME_Y, buf, sw_run ? C_GREEN : C_WHITE, 8);
			field_draw(&f_state, TIME_X, 180, sw_run ? "RUNNING " : "STOPPED ", sw_run ? C_GREEN : C_YELLOW, 3);
			if (sw_lap_valid) {
				buf[0] = 'L'; buf[1] = 'A'; buf[2] = 'P'; buf[3] = ' ';
				fmt_msc(buf + 4, sw_lap);
				field_draw(&f_lap, TIME_X, 215, buf, C_CYAN, 3);
			} else {
				field_draw(&f_lap, TIME_X, 215, "            ", C_CYAN, 3);
			}
		} else {                                     /* ---------- TIMER ---------- */
			uint32_t show;

			if (ev & 2u) {
				if (tm_run) {
					tm_rem = ((int32_t)(tm_end - now) > 0) ? tm_end - now : 0;
					tm_run = 0;
				} else if (tm_rem > 0) {
					tm_end = now + tm_rem; tm_run = 1; tm_done = 0;
				}
				log_event("timer run ", (uint32_t)tm_run);
			}
			if ((ev & 4u) && !tm_run) {
				tm_rem += 60000;
				if (tm_rem > 99u * 60000u) { tm_rem = 99u * 60000u; }
				tm_done = 0;
				log_event("timer ms ", tm_rem);
			}
			if (ev & 8u) { tm_run = 0; tm_rem = 0; tm_done = 0; log_event("timer clear ", 0); }
			if (tm_run && (int32_t)(tm_end - now) <= 0) {
				tm_run = 0; tm_rem = 0; tm_done = 1;
				uart_print("TIME UP\r\n");
			}
			show = tm_run ? tm_end - now : tm_rem;
			fmt_msc(buf, show);
			field_draw(&f_time, TIME_X, TIME_Y, buf, tm_done ? C_RED : (tm_run ? C_GREEN : C_WHITE), 8);
			field_draw(&f_state, TIME_X, 180, tm_done ? "TIME UP!" : (tm_run ? "RUNNING " : "STOPPED "),
				   tm_done ? C_RED : (tm_run ? C_GREEN : C_YELLOW), 3);
		}

		if ((now - led_t) >= (tm_done && scr == 2 ? 100u : 500u)) {   /* heartbeat (fast blink at TIME UP) */
			led_t = now;
			nrf_gpio_pin_toggle(LED0_PIN);
		}
	}
	return 0;
}
