/*
 * Bare Metal SPI driver + graphics demo for a 3.5" Raspberry Pi TFT
 * (Waveshare-style 480x320 module, ILI9486 behind an SPI -> 16-bit converter)
 * on the nRF54L15 DK. nrfx HAL only: no Zephyr kernel, no SPI driver.
 *
 * Functions: lcd_init, lcd_set_rotation, lcd_fill_screen, lcd_fill_rect,
 * lcd_draw_pixel, lcd_draw_hline/vline, lcd_draw_rect, lcd_draw_line,
 * lcd_draw_circle, lcd_fill_circle, lcd_draw_char, lcd_draw_string,
 * lcd_draw_uint, lcd_invert, lcd_display, lcd_sleep.
 * Debug log on UART (UARTE20, P1.04/P1.05, 115200 8N1).
 *
 * ---------------------------------------------------------------------------
 * PINS / SETTINGS - EDIT HERE
 * ---------------------------------------------------------------------------
 * SPI  : SPIM22 (or software bit-bang, see SPI_BITBANG), SCK = P1.11, MOSI = P1.12, MISO not connected, 8 MHz, mode 0
 *        (slot 22 is free: UARTE20 = UART, slot 21 stays free for I2C/TWIM21)
 * LCD  : CS = P2.06, RS (D/C) = P2.08, RST = P2.10   (plain GPIO, any pin works)
 * NOT verified on your DK: SPIM22 reaching P1.11/P1.12 and P2.06/08/10 free.
 * The DK IO voltage must be 3.3 V (Board Configurator); at 1.8 V the display
 * will not see a valid logic high.
 */
#include <stdint.h>
#include <stddef.h>
#include <nrfx.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_uarte.h>
#include <hal/nrf_spim.h>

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

/* ---- DIAGNOSTIC OPTIONS ---- */
#define LCD_PIN_TEST  0   /* 1 = at start, drive each display pin HIGH one at a time (check with a multimeter) */
#define SPI_BITBANG   1   /* 1 = software SPI on the same pins (rules out SPIM pin-routing problems), 0 = SPIM22 */

#define TOUCH_PROBE   1   /* 1 = read the XPT2046 touch chip once at start: proves SCK/MOSI/MISO wiring, power and 3.3 V levels */
#define TP_CS_PIN     NRF_GPIO_PIN_MAP(1, 14)   /* display pin 26 (T_CS) -> P1.14 (also LED3) */
#define TP_MISO_PIN   NRF_GPIO_PIN_MAP(1, 6)    /* display pin 21 (MISO) -> P1.06 */

/* ---- TOUCH (XPT2046) ---- */
#define TOUCH_ENABLE  1   /* 1 = after the LCD init run the touch + paint app (needs SPI_BITBANG 1) */
#define TOUCH_Z_MIN   300 /* pressure threshold: lower = more sensitive (see "z=" in the log) */
#define TOUCH_X_MIN   200 /* raw value at one edge of the panel  (typical 200..3900) */
#define TOUCH_X_MAX   3900
#define TOUCH_Y_MIN   200
#define TOUCH_Y_MAX   3900
#define TOUCH_SWAP_XY 1   /* 1 = raw X chip axis runs along screen Y. If the dot moves sideways when you move up/down, flip this */
#define TOUCH_INV_X   0   /* 1 = mirror left/right */
#define TOUCH_INV_Y   0   /* 1 = mirror up/down */

#if TOUCH_ENABLE && !SPI_BITBANG
#error "Touch uses software SPI on SCK/MOSI: set SPI_BITBANG 1 (SPIM owns those pins)"
#endif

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
static uint8_t chbuf[1536];        /* one character cell, up to scale 4 */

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
	if (scale > 4) { scale = 4; }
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

/* ================================ demo ================================ */
static void draw_demo(void)
{
	static const uint16_t bars[8] = { C_WHITE, C_YELLOW, C_CYAN, C_GREEN, C_MAGENTA, C_RED, C_BLUE, C_BLACK };

	lcd_fill_screen(C_BLACK);

	/* title bar */
	lcd_fill_rect(0, 0, g_w, 34, C_NAVY);
	lcd_draw_string(10, 9, "nRF54L15 + 3.5in SPI TFT", C_WHITE, C_NAVY, 2);

	/* colour bars */
	for (int i = 0; i < 8; i++) {
		lcd_fill_rect(i * (g_w / 8), 40, g_w / 8, 50, bars[i]);
	}

	/* shapes */
	lcd_draw_rect(10, 100, 100, 60, C_YELLOW);
	lcd_fill_rect(20, 110, 80, 40, C_ORANGE);
	lcd_draw_line(130, 100, 230, 160, C_GREEN);
	lcd_draw_line(130, 160, 230, 100, C_CYAN);
	lcd_draw_circle(290, 130, 30, C_MAGENTA);
	lcd_fill_circle(290, 130, 18, C_RED);
	lcd_draw_rect(340, 100, 130, 60, C_WHITE);
	lcd_draw_line(340, 100, 469, 159, C_GREY);

	/* text sizes */
	lcd_draw_string(10, 172, "Scale 1: The quick brown fox 0123456789", C_WHITE, C_BLACK, 1);
	lcd_draw_string(10, 186, "Scale 2: Hello TFT!", C_YELLOW, C_BLACK, 2);
	lcd_draw_string(10, 208, "Scale 3: SPI OK", C_GREEN, C_BLACK, 3);
	lcd_draw_string(10, 240, "Scale 4: nRF", C_CYAN, C_BLACK, 4);

	/* status area */
	lcd_draw_string(10, 284, "Uptime:", C_WHITE, C_BLACK, 2);
	lcd_draw_string(160, 284, "s", C_WHITE, C_BLACK, 2);
}

#if TOUCH_PROBE || TOUCH_ENABLE
/* Bit-bang one byte (mode 0) and read MISO on each rising edge. Slow on purpose: XPT2046 max clock is 2 MHz. */
static uint8_t tp_byte(uint8_t b)
{
	uint8_t r = 0;

	for (int k = 0; k < 8; k++) {
		if (b & 0x80) {
			nrf_gpio_pin_set(SPI_MOSI_PIN);
		} else {
			nrf_gpio_pin_clear(SPI_MOSI_PIN);
		}
		b <<= 1;
		for (volatile int d = 0; d < 20; d++) { __asm volatile("nop"); }
		nrf_gpio_pin_set(SPI_SCK_PIN);
		for (volatile int d = 0; d < 20; d++) { __asm volatile("nop"); }
		r = (uint8_t)((r << 1) | (nrf_gpio_pin_read(TP_MISO_PIN) ? 1 : 0));
		nrf_gpio_pin_clear(SPI_SCK_PIN);
	}
	return r;
}

/* One XPT2046 conversion: control byte, then 12 result bits (after one busy clock). */
static uint16_t tp_read(uint8_t ctrl)
{
	uint8_t a, b;

	nrf_gpio_pin_clear(TP_CS_PIN);
	(void)tp_byte(ctrl);
	a = tp_byte(0x00);
	b = tp_byte(0x00);
	nrf_gpio_pin_set(TP_CS_PIN);
	return (uint16_t)((((a & 0x7F) << 5) | (b >> 3)) & 0x0FFF);
}

__attribute__((unused)) static void touch_probe(void)
{
	static const uint8_t cmd[4] = { 0xD0, 0x90, 0xB0, 0xC0 };      /* X, Y, Z1, Z2 */
	static const char *const nm[4] = { " X=", " Y=", " Z1=", " Z2=" };
	uint16_t v[2][4];
	char num[12];
	int zero_pd = 1, ones_pu = 1;

	nrf_gpio_pin_set(TP_CS_PIN);
	nrf_gpio_cfg_output(TP_CS_PIN);
	uart_print("TOUCH PROBE: reading XPT2046 over the same SPI wires (no touch needed)\r\n");
	for (int cs = 1; cs >= 0; cs--) {              /* static MISO level test, no clock */
		int lv[2];

		if (cs) { nrf_gpio_pin_set(TP_CS_PIN); } else { nrf_gpio_pin_clear(TP_CS_PIN); }
		delay_ms(5);
		for (int m = 0; m < 2; m++) {
			nrf_gpio_cfg_input(TP_MISO_PIN, m ? NRF_GPIO_PIN_PULLUP : NRF_GPIO_PIN_PULLDOWN);
			delay_ms(5);
			lv[m] = nrf_gpio_pin_read(TP_MISO_PIN) ? 1 : 0;
		}
		uart_print(cs ? "  T_CS high: MISO level with pull-down=" : "  T_CS low : MISO level with pull-down=");
		uart_print(lv[0] ? "1" : "0");
		uart_print("  pull-up=");
		uart_print(lv[1] ? "1\r\n" : "0\r\n");
	}
	nrf_gpio_pin_set(TP_CS_PIN);
	uart_print("  (T_CS high must give 0 and 1 = line free. 0 and 0 = MISO held low: short / GND / wrong pin)\r\n");
	for (int mode = 0; mode < 2; mode++) {
		nrf_gpio_cfg_input(TP_MISO_PIN, mode ? NRF_GPIO_PIN_PULLUP : NRF_GPIO_PIN_PULLDOWN);
		delay_ms(5);
		uart_print(mode ? "  MISO pull-up  :" : "  MISO pull-down:");
		for (int i = 0; i < 4; i++) {
			v[mode][i] = tp_read(cmd[i]);
			u32_to_str(v[mode][i], num, 0);
			uart_print(nm[i]);
			uart_print(num);
		}
		uart_print("\r\n");
	}
	int zero_pu = 1;

	for (int i = 0; i < 4; i++) {
		if (v[0][i] != 0) { zero_pd = 0; }
		if (v[1][i] != 0x0FFF) { ones_pu = 0; }
		if (v[1][i] != 0) { zero_pu = 0; }
	}
	if (zero_pu) {
		uart_print("  RESULT: MISO is stuck LOW even with pull-up -> NOT a real touch answer.\r\n"
			   "          Likely the MISO wire is on a GND pin / wrong display pin, shorted, or T_CS is not reaching pin 26.\r\n"
			   "          Check display pin 21 -> P1.06 (continuity pin 21 to GND must be OPEN) and pin 26 -> P1.14.\r\n");
	} else if (zero_pd && ones_pu) {
		uart_print("  RESULT: MISO is NOT driven -> touch chip silent. Check pin 21 -> P1.06, pin 26 -> P1.14,\r\n"
			   "          SCK/MOSI wires, 5 V power, DK IO = 3.3 V, common GND.\r\n");
	} else {
		uart_print("  RESULT: something drives MISO -> touch chip answers: SPI wiring, power and levels look OK.\r\n");
	}
}
#endif

#if TOUCH_ENABLE
/* ======================= Touch + paint app ======================= */
static uint16_t tp_avg(uint8_t cmd)
{
	uint16_t v[5], t;

	(void)tp_read(cmd);                              /* first conversion after a channel change is unreliable */
	for (int i = 0; i < 5; i++) {
		v[i] = tp_read(cmd);
	}
	for (int i = 1; i < 5; i++) {                    /* insertion sort */
		t = v[i];
		int j = i - 1;

		while (j >= 0 && v[j] > t) {
			v[j + 1] = v[j];
			j--;
		}
		v[j + 1] = t;
	}
	return (uint16_t)((v[1] + v[2] + v[3]) / 3);     /* mean of the middle three */
}

static int map_axis(int raw, int rmin, int rmax, int size, int inv)
{
	long v = ((long)(raw - rmin) * size) / (rmax - rmin);

	if (v < 0) { v = 0; }
	if (v > size - 1) { v = size - 1; }
	return inv ? (int)(size - 1 - v) : (int)v;
}

/* Returns 1 while pressed. raw values and screen position are filled in. */
static int touch_get(int *sx, int *sy, uint16_t *rx, uint16_t *ry, uint16_t *rz)
{
	uint16_t z1 = tp_read(0xB0), z2 = tp_read(0xC0);
	int z = (int)z1 + 4095 - (int)z2;
	int a, b;

	if (z1 == 0 && z2 == 0) {                        /* chip not answering: do not fake a touch */
		*rz = 0;
		return 0;
	}
	if (z < 0) { z = 0; }
	*rz = (uint16_t)z;
	if (z < TOUCH_Z_MIN) {
		return 0;
	}
	*rx = tp_avg(0xD0);
	*ry = tp_avg(0x90);
#if TOUCH_SWAP_XY
	a = *ry; b = *rx;
#else
	a = *rx; b = *ry;
#endif
	*sx = map_axis(a, TOUCH_X_MIN, TOUCH_X_MAX, g_w, TOUCH_INV_X);
	*sy = map_axis(b, TOUCH_Y_MIN, TOUCH_Y_MAX, g_h, TOUCH_INV_Y);
	return 1;
}

static void uart_num(const char *label, uint32_t v)
{
	char n[12];

	u32_to_str(v, n, 0);
	uart_print(label);
	uart_print(n);
}

#define PAL_H 30
static const uint16_t pal[7] = { C_WHITE, C_RED, C_GREEN, C_BLUE, C_YELLOW, C_CYAN, C_MAGENTA };

static void draw_palette(int sel)
{
	int bw = g_w / 8;

	for (int i = 0; i < 7; i++) {
		lcd_fill_rect(i * bw, 0, bw, PAL_H, pal[i]);
		if (i == sel) {
			lcd_draw_rect(i * bw, 0, bw, PAL_H, C_BLACK);
			lcd_draw_rect(i * bw + 1, 1, bw - 2, PAL_H - 2, C_BLACK);
		}
	}
	lcd_fill_rect(7 * bw, 0, g_w - 7 * bw, PAL_H, C_GREY);
	lcd_draw_string(7 * bw + 8, 7, "CLR", C_WHITE, C_GREY, 2);
}

static void touch_app(void)
{
	int sx = 0, sy = 0, sel = 0, was = 0, cnt = 0;
	uint16_t rx = 0, ry = 0, rz = 0;
	uint16_t color = pal[0];

	lcd_fill_screen(C_BLACK);
	draw_palette(sel);
	lcd_draw_string(10, 290, "Touch the screen to draw", C_GREY, C_BLACK, 2);
	uart_print("TOUCH APP running: press the screen. Log: raw x,y,z -> screen x,y\r\n");

	while (1) {
		int down = touch_get(&sx, &sy, &rx, &ry, &rz);

		if (down) {
			nrf_gpio_pin_set(LED0_PIN);
			if (!was || ++cnt >= 10) {           /* print on press, then every 10th sample */
				cnt = 0;
				uart_num("TOUCH raw x=", rx);
				uart_num(" y=", ry);
				uart_num(" z=", rz);
				uart_num("  -> screen x=", (uint32_t)sx);
				uart_num(" y=", (uint32_t)sy);
				uart_print("\r\n");
			}
			if (sy < PAL_H) {                    /* palette row */
				int i = sx / (g_w / 8);

				if (i >= 7) {
					lcd_fill_rect(0, PAL_H, g_w, g_h - PAL_H, C_BLACK);
				} else if (i != sel) {
					sel = i;
					color = pal[i];
					draw_palette(sel);
				}
			} else {
				lcd_fill_rect(sx - 2, sy - 2, 5, 5, color);
			}
		} else {
			nrf_gpio_pin_clear(LED0_PIN);
			if (was) {
				uart_print("TOUCH released\r\n");
			}
		}
		was = down;
		delay_ms(10);
	}
}
#endif

#if LCD_PIN_TEST
/*
 * Pin test: changes ONE display signal at a time for about 5 seconds.
 * Measure that pin on the display header against GND with a multimeter and
 * compare with the log. CS idles HIGH (display deselected) so stray clock
 * edges are ignored; every other pin idles LOW.
 */
static void pin_test(void)
{
	static const struct { uint32_t pin; int idle; const char *msg; } t[5] = {
		{ LCD_RST_PIN,  0, "RST  P2.10 -> display pin 22: now ~3.3 V (otherwise 0 V)\r\n" },
		{ LCD_CS_PIN,   1, "CS   P2.06 -> display pin 24: now ~0 V (otherwise 3.3 V)\r\n" },
		{ LCD_RS_PIN,   0, "DC   P2.08 -> display pin 18: now ~3.3 V (otherwise 0 V)\r\n" },
		{ SPI_SCK_PIN,  0, "SCK  P1.11 -> display pin 23: now ~3.3 V (otherwise 0 V)\r\n" },
		{ SPI_MOSI_PIN, 0, "MOSI P1.12 -> display pin 19: now ~3.3 V (otherwise 0 V)\r\n" },
	};

	for (int i = 0; i < 5; i++) {
		if (t[i].idle) {
			nrf_gpio_pin_set(t[i].pin);
		} else {
			nrf_gpio_pin_clear(t[i].pin);
		}
		nrf_gpio_cfg_output(t[i].pin);
	}
	uart_print("PIN TEST: measure each display pin to GND with a multimeter\r\n");
	for (int i = 0; i < 5; i++) {
		uart_print(t[i].msg);
		if (t[i].idle) {
			nrf_gpio_pin_clear(t[i].pin);
		} else {
			nrf_gpio_pin_set(t[i].pin);
		}
		delay_ms(5000);
		if (t[i].idle) {
			nrf_gpio_pin_set(t[i].pin);
		} else {
			nrf_gpio_pin_clear(t[i].pin);
		}
		delay_ms(1000);
	}
	uart_print("PIN TEST done\r\n");
}
#endif

int main(void)
{
	uint32_t seconds = 0;

	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_pin_clear(LED0_PIN);

	uart_init();
	uart_print("\r\nLCD35_SPI (SPIM22, SCK=P1.11, MOSI=P1.12, CS=P2.06, RS=P2.08, RST=P2.10)\r\n");

	nrf_gpio_pin_set(TP_CS_PIN);                 /* keep the touch chip deselected */
	nrf_gpio_cfg_output(TP_CS_PIN);
	nrf_gpio_pin_set(LCD_CS_PIN);                /* and the LCD */
	nrf_gpio_cfg_output(LCD_CS_PIN);

#if LCD_PIN_TEST
	pin_test();
#endif

	spi_init();
#if SPI_BITBANG
	uart_print("SPI ready (software bit-bang, mode 0)\r\n");
#else
	uart_print("SPI ready (SPIM22, 8 MHz, mode 0)\r\n");
#endif
#if TOUCH_PROBE
	spi_init();
	touch_probe();
#endif

	lcd_init();
	uart_print("LCD init done\r\n");

	draw_demo();
	uart_print("Demo drawn\r\n");
#if TOUCH_ENABLE
	delay_ms(3000);
	touch_app();                                 /* never returns */
#endif

	while (1) {
		lcd_draw_uint(105, 284, seconds, 3, C_YELLOW, C_BLACK, 2);
		nrf_gpio_pin_toggle(LED0_PIN);
		if (g_spi_errors) {
			uart_print("WARNING: SPI timeout\r\n");
			g_spi_errors = 0;
		}
		delay_ms(1000);
		seconds++;
	}
	return 0;
}
