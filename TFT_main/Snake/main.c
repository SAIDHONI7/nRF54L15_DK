/*
 * Bare Metal project 2: SNAKE on the 3.5" SPI TFT, played with the four DK buttons.
 * nrfx HAL only: no Zephyr kernel, no SPI/GPIO driver.
 *
 * Buttons (active low, internal pull-up):  B0 = P1.13   B1 = P1.09   B2 = P1.08   B3 = P0.04
 *   SNAKE_ABSOLUTE 0 (default, turn relative to the snake):
 *       B0 turn left   B1 turn right   B2 pause / resume   B3 restart
 *   SNAKE_ABSOLUTE 1 (fixed directions):
 *       B0 left   B1 up   B2 down   B3 right
 *   Any button starts the game from the title screen and restarts it after GAME OVER.
 *
 * KEYBOARD: the DK's USB serial port also carries your keys. Open Tera Term on the DK's COM port
 * (115200 8N1), click inside its window and play with the ARROW KEYS or W A S D.
 *   P or SPACE = pause / resume    R = restart    any key starts / restarts the game
 * Keyboard directions are always absolute (up / down / left / right). Buttons and keys can be mixed.
 *
 * Field: 30 x 18 cells of 16 px. Score and best score in the top bar; the four squares at the
 * top right show the live state of B0..B3 (grey = released, red = pressed).
 * Display wires (unchanged): DC P2.08, CS P2.06, RST P2.10, SCK P1.11, MOSI P1.12, +5V, GND,
 * T_CS to 3.3 V. Nothing on the MISO pin (display pin 21).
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

/* ---- Snake options ---- */
#define SNAKE_ABSOLUTE 0   /* 0 = B0 left / B1 right (relative turns), 1 = B0 left, B1 up, B2 down, B3 right */
#define SNAKE_WRAP     0   /* 1 = the snake passes through the walls, 0 = walls are deadly */
#define STEP_START_MS  200 /* time per move at the start */
#define STEP_MIN_MS    80  /* fastest speed */
#define STEP_DEC_MS    6   /* faster by this much for every food eaten */
#if SNAKE_ABSOLUTE
#define PAUSE_HINT "P = resume"
#else
#define PAUSE_HINT "P or B2 = resume"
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

/* ======================= keyboard over the UART (receive) ======================= */
/*
 * Incoming bytes go through the UARTE's small FIFO and are written to RAM (EasyDMA) in blocks,
 * so the last bytes of a key press can sit in the FIFO and only show up when more bytes arrive.
 * An arrow key is 3 bytes (ESC [ A), so without a flush it would act only after the NEXT press.
 * Fix: when no byte has arrived for 2 ms (the key press is over), STOPRX is triggered. That
 * flushes the FIFO into RAM, and the receiver is started again after the bytes are read.
 * A free slot in kb_buf holds 0xFF (never sent by a terminal); the code finds new bytes by
 * scanning for another value. Tera Term sends arrows as ESC [ A/B/C/D (or ESC O A/B/C/D).
 */
#ifndef KB_BUF
#define KB_BUF 64
#endif
enum { KEY_UP = 0x101, KEY_DOWN, KEY_RIGHT, KEY_LEFT };

static uint8_t kb_buf[KB_BUF];
static uint16_t kb_r;                               /* next slot to read */
static int kb_esc;                                  /* 0 = normal, 1 = after ESC, 2 = after ESC [ */
static int kb_stopped;                              /* receiver stopped by a flush, start it again when drained */
static int kb_pend;                                 /* bytes arrived since the last flush */
static uint32_t kb_last;                            /* time (ms) of the last arrival we noticed */

static void kb_arm(void)
{
	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_ENDRX);
	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_RXDRDY);
	nrf_uarte_rx_buffer_set(UART_REG, kb_buf, KB_BUF);
	nrf_uarte_task_trigger(UART_REG, NRF_UARTE_TASK_STARTRX);
	kb_r = 0;
	kb_stopped = 0;
	kb_pend = 0;
}

static void kb_init(void)
{
	for (int i = 0; i < KB_BUF; i++) {
		kb_buf[i] = 0xFF;
	}
	kb_esc = 0;
	kb_arm();
}

/* Stop the receiver: the bytes still in the FIFO are written to kb_buf, then ENDRX is raised. */
static void kb_flush(void)
{
	uint32_t guard = 200000;

	nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_ENDRX);
	nrf_uarte_task_trigger(UART_REG, NRF_UARTE_TASK_STOPRX);
	while (!nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_ENDRX) && --guard) {
	}
	kb_stopped = 1;
	kb_pend = 0;
}

/* Returns -1 when there is no new key, else KEY_UP / KEY_DOWN / KEY_LEFT / KEY_RIGHT or the ASCII code. */
static int kb_get(void)
{
	for (;;) {
		if (kb_r < KB_BUF && kb_buf[kb_r] != 0xFF) {
			uint8_t c = kb_buf[kb_r];

			kb_buf[kb_r++] = 0xFF;
			if (kb_esc == 0) {
				if (c == 0x1B) { kb_esc = 1; continue; }
				return c;
			}
			if (kb_esc == 1) {
				if (c == '[' || c == 'O') { kb_esc = 2; continue; }
				kb_esc = 0;
				return c;
			}
			kb_esc = 0;
			if (c == 'A') { return KEY_UP; }
			if (c == 'B') { return KEY_DOWN; }
			if (c == 'C') { return KEY_RIGHT; }
			if (c == 'D') { return KEY_LEFT; }
			continue;
		}
		/* nothing left to read in RAM */
		if (kb_stopped || kb_r >= KB_BUF) {
			if (kb_stopped || nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_ENDRX)) {
				kb_arm();                              /* start receiving again from the top of the buffer */
			}
			return -1;
		}
		if (nrf_uarte_event_check(UART_REG, NRF_UARTE_EVENT_RXDRDY)) {
			nrf_uarte_event_clear(UART_REG, NRF_UARTE_EVENT_RXDRDY);
			kb_pend = 1;
			kb_last = millis();
		}
		if (kb_pend && (uint32_t)(millis() - kb_last) >= 2u) {
			kb_flush();                                /* key press is over: push the FIFO into RAM */
			continue;
		}
		return -1;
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

/* ================================ Snake ================================ */
#define CELL     16
#define COLS     30
#define ROWS     18
#define FIELD_Y  32
#define MAXLEN   (COLS * ROWS)

enum { ST_TITLE, ST_PLAY, ST_PAUSE, ST_OVER };
enum { D_UP, D_RIGHT, D_DOWN, D_LEFT };

static uint8_t sx[MAXLEN], sy[MAXLEN];             /* ring buffer of snake cells, newest = s_head */
static uint16_t s_head, s_len;
static uint8_t grid[ROWS][COLS];                   /* 1 = snake body */
static uint8_t fx, fy;                             /* food cell */
static int dir, pend_dir;
static uint32_t score, best, step_ms, rng = 2463534242u;
static uint8_t btn_shown[4] = { 2, 2, 2, 2 };      /* top-right squares (2 = redraw) */

static uint32_t rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

static int slen(const char *s)
{
	int n = 0;

	while (s[n]) { n++; }
	return n;
}

static void ctext(int y, const char *s, uint16_t col, int scale)
{
	lcd_draw_string((g_w - slen(s) * 6 * scale) / 2, y, s, col, C_BLACK, scale);
}

static void cell_fill(int x, int y, uint16_t c)  { lcd_fill_rect(x * CELL + 1, FIELD_Y + y * CELL + 1, CELL - 2, CELL - 2, c); }
static void cell_clear(int x, int y)             { lcd_fill_rect(x * CELL, FIELD_Y + y * CELL, CELL, CELL, C_BLACK); }
static void food_draw(void)                      { lcd_fill_circle(fx * CELL + CELL / 2, FIELD_Y + fy * CELL + CELL / 2, 6, C_RED); }
static uint16_t tail_index(void)                 { return (uint16_t)((s_head + MAXLEN - s_len + 1) % MAXLEN); }

/* Four squares in the top bar: grey = released, red = pressed. Also logs changes on the UART. */
static void buttons_show(void)
{
	char l[24] = "BTN raw B0..B3: 0000\r\n";
	int changed = 0;

	for (int i = 0; i < 4; i++) {
		if (btn_raw[i] != btn_shown[i]) {
			if (btn_shown[i] != 2) { changed = 1; }
			btn_shown[i] = btn_raw[i];
			lcd_fill_rect(340 + i * 34, 7, 26, 18, btn_raw[i] ? C_GREY : C_RED);
		}
		l[16 + i] = btn_raw[i] ? '1' : '0';
	}
	if (changed) {
		uart_print(l);
	}
}

static void hdr_numbers(void)
{
	lcd_draw_uint(80, 8, score, 3, C_YELLOW, C_NAVY, 2);
	lcd_draw_uint(200, 8, best, 3, C_YELLOW, C_NAVY, 2);
}

static void draw_header(void)
{
	lcd_fill_rect(0, 0, g_w, FIELD_Y, C_NAVY);
	lcd_draw_string(8, 8, "SCORE", C_WHITE, C_NAVY, 2);
	lcd_draw_string(140, 8, "BEST", C_WHITE, C_NAVY, 2);
	hdr_numbers();
	for (int i = 0; i < 4; i++) {
		btn_shown[i] = 2;
	}
}

/* Pick a random free cell for the food (uniform, always terminates while a cell is free). */
static void place_food(void)
{
	uint32_t k = rnd() % (uint32_t)(MAXLEN - s_len);

	for (int y = 0; y < ROWS; y++) {
		for (int x = 0; x < COLS; x++) {
			if (!grid[y][x]) {
				if (k == 0) { fx = (uint8_t)x; fy = (uint8_t)y; return; }
				k--;
			}
		}
	}
}

static void game_new(void)
{
	for (int y = 0; y < ROWS; y++) {
		for (int x = 0; x < COLS; x++) {
			grid[y][x] = 0;
		}
	}
	s_len = 3;
	s_head = 2;
	for (int i = 0; i < 3; i++) {
		sx[i] = (uint8_t)(5 + i);
		sy[i] = ROWS / 2;
		grid[ROWS / 2][5 + i] = 1;
	}
	dir = pend_dir = D_RIGHT;
	score = 0;
	step_ms = STEP_START_MS;
	lcd_fill_rect(0, FIELD_Y, g_w, g_h - FIELD_Y, C_BLACK);
	draw_header();
	for (int i = 0; i < 3; i++) {
		cell_fill(sx[i], sy[i], i == 2 ? C_YELLOW : C_GREEN);
	}
	place_food();
	food_draw();
}

static void redraw_all(void)
{
	uint16_t t = tail_index();

	lcd_fill_rect(0, FIELD_Y, g_w, g_h - FIELD_Y, C_BLACK);
	for (uint16_t i = 0; i < s_len; i++) {
		uint16_t k = (uint16_t)((t + i) % MAXLEN);

		cell_fill(sx[k], sy[k], i == s_len - 1 ? C_YELLOW : C_GREEN);
	}
	food_draw();
}

/* One move. 0 = ok, 1 = crashed, 2 = board full (win). */
static int game_step(void)
{
	int nx = sx[s_head], ny = sy[s_head];
	int eat;

	switch (dir) {
	case D_UP:    ny--; break;
	case D_RIGHT: nx++; break;
	case D_DOWN:  ny++; break;
	default:      nx--; break;
	}
#if SNAKE_WRAP
	nx = (nx + COLS) % COLS;
	ny = (ny + ROWS) % ROWS;
#else
	if (nx < 0 || nx >= COLS || ny < 0 || ny >= ROWS) {
		return 1;
	}
#endif
	eat = (nx == fx && ny == fy);
	if (!eat) {                                      /* the tail moves away first */
		uint16_t t = tail_index();

		grid[sy[t]][sx[t]] = 0;
		cell_clear(sx[t], sy[t]);
		s_len--;
	}
	if (grid[ny][nx]) {
		return 1;                                    /* bit itself */
	}
	cell_fill(sx[s_head], sy[s_head], C_GREEN);      /* old head becomes body */
	s_head = (uint16_t)((s_head + 1) % MAXLEN);
	sx[s_head] = (uint8_t)nx;
	sy[s_head] = (uint8_t)ny;
	s_len++;
	grid[ny][nx] = 1;
	cell_fill(nx, ny, C_YELLOW);
	if (eat) {
		score++;
		if (score > best) { best = score; }
		step_ms = (step_ms > STEP_MIN_MS + STEP_DEC_MS) ? step_ms - STEP_DEC_MS : STEP_MIN_MS;
		hdr_numbers();
		if (s_len >= MAXLEN) {
			return 2;
		}
		place_food();
		food_draw();
	}
	return 0;
}

static void overlay(const char *l1, const char *l2, uint16_t col)
{
	lcd_fill_rect(60, 110, 360, 110, C_BLACK);
	lcd_draw_rect(60, 110, 360, 110, col);
	lcd_draw_rect(61, 111, 358, 108, col);
	lcd_draw_string(60 + (360 - slen(l1) * 24) / 2, 128, l1, col, C_BLACK, 4);
	lcd_draw_string(60 + (360 - slen(l2) * 12) / 2, 185, l2, C_WHITE, C_BLACK, 2);
}

static void title_screen(void)
{
	lcd_fill_screen(C_BLACK);
	draw_header();
	lcd_draw_string(120, 56, "SNAKE", C_GREEN, C_BLACK, 8);
	ctext(140, "Press any button or key", C_YELLOW, 2);
#if SNAKE_ABSOLUTE
	ctext(180, "Buttons: B0 left  B1 up", C_GREY, 2);
	ctext(204, "B2 down  B3 right", C_GREY, 2);
#else
	ctext(180, "Buttons: B0 left  B1 right", C_GREY, 2);
	ctext(204, "B2 pause  B3 restart", C_GREY, 2);
#endif
	ctext(240, "Keyboard (Tera Term): arrows or WASD", C_CYAN, 2);
	ctext(264, "P pause    R restart", C_CYAN, 2);
}

int main(void)
{
	int state = ST_TITLE;
	uint32_t last_tick = 0, over_t = 0, led_t = 0;

	nrf_gpio_cfg_output(LED0_PIN);
	nrf_gpio_pin_clear(LED0_PIN);

	uart_init();
	uart_print("\r\nSnake on the TFT\r\n");

	nrf_gpio_pin_set(LCD_CS_PIN);
	nrf_gpio_cfg_output(LCD_CS_PIN);
	spi_init();
	timebase_init();
	{
		uint32_t a = SysTick->VAL, b = SysTick->VAL;

		uart_print(a != b ? "SysTick counting OK\r\n" : "WARNING: SysTick is not counting, the game will not move\r\n");
	}
	buttons_init();
	kb_init();

	lcd_init();
	title_screen();
	uart_print("Press any DK button, or a key in this Tera Term window, to start\r\n");
	uart_print("Keyboard: arrow keys or W A S D, P = pause, R = restart\r\n");

	while (1) {
		uint32_t now = millis();
		uint32_t ev = buttons_poll(now);
		int kwant = -1, kpause = 0, krestart = 0, kany = 0, k;

		buttons_show();
		while ((k = kb_get()) >= 0) {                   /* keyboard keys arrived over the UART */
			kany = 1;
			{
				const char *nm = k == KEY_UP ? "KEY up\r\n" : k == KEY_DOWN ? "KEY down\r\n" :
						 k == KEY_LEFT ? "KEY left\r\n" : k == KEY_RIGHT ? "KEY right\r\n" : 0;

				if (nm) {
					uart_print(nm);
				} else {
					char kb[10] = "KEY x\r\n";

					kb[4] = (k >= 0x20 && k <= 0x7E) ? (char)k : '?';
					uart_print(kb);
				}
			}
			if (k == KEY_UP || k == 'w' || k == 'W') { kwant = D_UP; }
			else if (k == KEY_DOWN || k == 's' || k == 'S') { kwant = D_DOWN; }
			else if (k == KEY_LEFT || k == 'a' || k == 'A') { kwant = D_LEFT; }
			else if (k == KEY_RIGHT || k == 'd' || k == 'D') { kwant = D_RIGHT; }
			else if (k == 'p' || k == 'P' || k == ' ') { kpause = 1; }
			else if (k == 'r' || k == 'R') { krestart = 1; }
		}

		if (state == ST_TITLE) {
			if (ev || kany) {
				rng ^= now * 2654435761u + 12345u;     /* seed from the moment of the press */
				game_new();
				state = ST_PLAY;
				last_tick = now;
				uart_print("Game start\r\n");
			}
		} else if (state == ST_PLAY) {
#if SNAKE_ABSOLUTE
			int want = -1;

			if (ev & 1u) { want = D_LEFT; } else if (ev & 2u) { want = D_UP; }
			else if (ev & 4u) { want = D_DOWN; } else if (ev & 8u) { want = D_RIGHT; }
			if (want >= 0 && ((want + 2) & 3) != dir) {
				pend_dir = want;
			}
#else
			if ((ev & 1u) && pend_dir == dir) { pend_dir = (dir + 3) & 3; }   /* one turn per move */
			if ((ev & 2u) && pend_dir == dir) { pend_dir = (dir + 1) & 3; }
			if (ev & 4u) {
				state = ST_PAUSE;
				overlay("PAUSED", PAUSE_HINT, C_YELLOW);
			}
			if (ev & 8u) {
				game_new();
				last_tick = now;
				uart_print("Restart\r\n");
			}
#endif
			if (kwant >= 0 && ((kwant + 2) & 3) != dir) {   /* keyboard: absolute direction, no U-turn */
				pend_dir = kwant;
			}
			if (kpause && state == ST_PLAY) {
				state = ST_PAUSE;
				overlay("PAUSED", PAUSE_HINT, C_YELLOW);
			}
			if (krestart) {
				game_new();
				last_tick = now;
				uart_print("Restart\r\n");
			}
			if (state == ST_PLAY && (now - last_tick) >= step_ms) {
				int r;

				last_tick = now;
				dir = pend_dir;
				r = game_step();
				if (r) {
					char n[12];

					state = ST_OVER;
					over_t = now;
					overlay(r == 2 ? "YOU WIN!" : "GAME OVER", "Press any button or key", r == 2 ? C_GREEN : C_RED);
					u32_to_str(score, n, 0);
					uart_print(r == 2 ? "You win, score " : "Game over, score ");
					uart_print(n);
					uart_print("\r\n");
				}
			}
		} else if (state == ST_PAUSE) {
			if ((ev & 4u) || kpause) {
				redraw_all();
				state = ST_PLAY;
				last_tick = now;
			}
		} else {                                        /* ST_OVER */
			if ((ev || kany) && (now - over_t) >= 800) {            /* ignore the press that caused the crash */
				game_new();
				state = ST_PLAY;
				last_tick = now;
			}
		}

		if ((now - led_t) >= 500u) {                    /* heartbeat */
			led_t = now;
			nrf_gpio_pin_toggle(LED0_PIN);
		}
	}
	return 0;
}
