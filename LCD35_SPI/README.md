# LCD35_SPI - nRF54L15 DK + 3.5" Raspberry Pi TFT (Bare Metal, SPI)

Assumed display: Waveshare-style 3.5" RPi LCD, 480x320, ILI9486 behind an SPI-to-16-bit
converter, XPT2046 touch (touch is NOT used in this project). Init sequence follows the
Linux "waveshare,rpi-lcd-35" driver. NOT tested on your hardware.

## Wiring (display 26-pin header -> DK)
| Display pin | Signal   | DK pin  | Note |
|-------------|----------|---------|------|
| 1 or 17     | 3.3V     | DK VDD  | DK IO voltage must be set to 3.3 V |
| 2 or 4      | 5V       | DK 5V   | P30/P31/P32 pin 1 is 5 V (check silkscreen) |
| 6,9,14,20,25| GND      | DK GND  | connect at least one |
| 19          | LCD_SI (MOSI) | P1.12 | SPIM22 MOSI |
| 23          | LCD_SCK  | P1.11   | SPIM22 SCK (clock pin) |
| 24          | LCD_CS   | P2.06   | plain GPIO |
| 18          | LCD_RS (D/C) | P2.08 | plain GPIO |
| 22          | RST      | P2.10   | plain GPIO |
| 11,21,26    | TP_IRQ, TP_SO, TP_CS | not connected | touch, later |

Header pin numbers are the display's own 26-pin connector (pin 1 = 3.3 V).

## Build (nRF Connect terminal)
    $APP = "C:\ncs\nrf-bm\LCD35_SPI"
    cd C:\ncs\nrf-bm\v2.0.1
    west build -p -b bm_nrf54l15dk/nrf54l15/cpuapp/s115_softdevice -d "$APP\build_bm" $APP
    west flash -d "$APP\build_bm"

Tera Term (115200 8N1) shows: SPI ready, LCD init done, Demo drawn.
LED0 toggles every second. The screen shows a title, colour bars, shapes, text and an uptime counter.

## Knobs in src/main.c
LCD_ROTATION 0..3 (try each if the image is mirrored/rotated), LCD_BGR (set 0 if red/blue swapped),
SPI_FREQ, SPI_SCK_PIN, SPI_MOSI_PIN, LCD_CS_PIN, LCD_RS_PIN, LCD_RST_PIN.

PREVIEW_simulated.png is rendered by a host-side simulation of the SPI byte stream, not a photo.
