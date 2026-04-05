/*
 * Movecall Moji2 ESP32-C5 Hardware Test Firmware
 * Shows results on the ST77916 display (no serial needed).
 * Power the board via external supply to avoid UART/I2C conflict.
 */

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st77916.h"

static const char *TAG = "HW_TEST";

/* ============================================================
 * ST77916 Init Commands
 * ============================================================ */
static const st77916_lcd_init_cmd_t lcd_init_cmds[] = {
    {0xF0, (uint8_t []){0x28}, 1, 0}, {0xF2, (uint8_t []){0x28}, 1, 0},
    {0x73, (uint8_t []){0xF0}, 1, 0}, {0x7C, (uint8_t []){0xD1}, 1, 0},
    {0x83, (uint8_t []){0xE0}, 1, 0}, {0x84, (uint8_t []){0x61}, 1, 0},
    {0xF2, (uint8_t []){0x82}, 1, 0}, {0xF0, (uint8_t []){0x00}, 1, 0},
    {0xF0, (uint8_t []){0x01}, 1, 0}, {0xF1, (uint8_t []){0x01}, 1, 0},
    {0xB0, (uint8_t []){0x56}, 1, 0}, {0xB1, (uint8_t []){0x4D}, 1, 0},
    {0xB2, (uint8_t []){0x24}, 1, 0}, {0xB4, (uint8_t []){0x87}, 1, 0},
    {0xB5, (uint8_t []){0x44}, 1, 0}, {0xB6, (uint8_t []){0x8B}, 1, 0},
    {0xB7, (uint8_t []){0x40}, 1, 0}, {0xB8, (uint8_t []){0x86}, 1, 0},
    {0xBA, (uint8_t []){0x00}, 1, 0}, {0xBB, (uint8_t []){0x08}, 1, 0},
    {0xBC, (uint8_t []){0x08}, 1, 0}, {0xBD, (uint8_t []){0x00}, 1, 0},
    {0xC0, (uint8_t []){0x80}, 1, 0}, {0xC1, (uint8_t []){0x10}, 1, 0},
    {0xC2, (uint8_t []){0x37}, 1, 0}, {0xC3, (uint8_t []){0x80}, 1, 0},
    {0xC4, (uint8_t []){0x10}, 1, 0}, {0xC5, (uint8_t []){0x37}, 1, 0},
    {0xC6, (uint8_t []){0xA9}, 1, 0}, {0xC7, (uint8_t []){0x41}, 1, 0},
    {0xC8, (uint8_t []){0x01}, 1, 0}, {0xC9, (uint8_t []){0xA9}, 1, 0},
    {0xCA, (uint8_t []){0x41}, 1, 0}, {0xCB, (uint8_t []){0x01}, 1, 0},
    {0xD0, (uint8_t []){0x91}, 1, 0}, {0xD1, (uint8_t []){0x68}, 1, 0},
    {0xD2, (uint8_t []){0x68}, 1, 0},
    {0xF5, (uint8_t []){0x00, 0xA5}, 2, 0},
    {0xDD, (uint8_t []){0x4F}, 1, 0}, {0xDE, (uint8_t []){0x4F}, 1, 0},
    {0xF1, (uint8_t []){0x10}, 1, 0}, {0xF0, (uint8_t []){0x00}, 1, 0},
    {0xF0, (uint8_t []){0x02}, 1, 0},
    {0xE0, (uint8_t []){0xF0,0x0A,0x10,0x09,0x09,0x36,0x35,0x33,0x4A,0x29,0x15,0x15,0x2E,0x34}, 14, 0},
    {0xE1, (uint8_t []){0xF0,0x0A,0x0F,0x08,0x08,0x05,0x34,0x33,0x4A,0x39,0x15,0x15,0x2D,0x33}, 14, 0},
    {0xF0, (uint8_t []){0x10}, 1, 0}, {0xF3, (uint8_t []){0x10}, 1, 0},
    {0xE0, (uint8_t []){0x07}, 1, 0}, {0xE1, (uint8_t []){0x00}, 1, 0},
    {0xE2, (uint8_t []){0x00}, 1, 0}, {0xE3, (uint8_t []){0x00}, 1, 0},
    {0xE4, (uint8_t []){0xE0}, 1, 0}, {0xE5, (uint8_t []){0x06}, 1, 0},
    {0xE6, (uint8_t []){0x21}, 1, 0}, {0xE7, (uint8_t []){0x01}, 1, 0},
    {0xE8, (uint8_t []){0x05}, 1, 0}, {0xE9, (uint8_t []){0x02}, 1, 0},
    {0xEA, (uint8_t []){0xDA}, 1, 0}, {0xEB, (uint8_t []){0x00}, 1, 0},
    {0xEC, (uint8_t []){0x00}, 1, 0}, {0xED, (uint8_t []){0x0F}, 1, 0},
    {0xEE, (uint8_t []){0x00}, 1, 0}, {0xEF, (uint8_t []){0x00}, 1, 0},
    {0xF8, (uint8_t []){0x00}, 1, 0}, {0xF9, (uint8_t []){0x00}, 1, 0},
    {0xFA, (uint8_t []){0x00}, 1, 0}, {0xFB, (uint8_t []){0x00}, 1, 0},
    {0xFC, (uint8_t []){0x00}, 1, 0}, {0xFD, (uint8_t []){0x00}, 1, 0},
    {0xFE, (uint8_t []){0x00}, 1, 0}, {0xFF, (uint8_t []){0x00}, 1, 0},
    {0x60, (uint8_t []){0x40}, 1, 0}, {0x61, (uint8_t []){0x04}, 1, 0},
    {0x62, (uint8_t []){0x00}, 1, 0}, {0x63, (uint8_t []){0x42}, 1, 0},
    {0x64, (uint8_t []){0xD9}, 1, 0}, {0x65, (uint8_t []){0x00}, 1, 0},
    {0x66, (uint8_t []){0x00}, 1, 0}, {0x67, (uint8_t []){0x00}, 1, 0},
    {0x68, (uint8_t []){0x00}, 1, 0}, {0x69, (uint8_t []){0x00}, 1, 0},
    {0x6A, (uint8_t []){0x00}, 1, 0}, {0x6B, (uint8_t []){0x00}, 1, 0},
    {0x70, (uint8_t []){0x40}, 1, 0}, {0x71, (uint8_t []){0x03}, 1, 0},
    {0x72, (uint8_t []){0x00}, 1, 0}, {0x73, (uint8_t []){0x42}, 1, 0},
    {0x74, (uint8_t []){0xD8}, 1, 0}, {0x75, (uint8_t []){0x00}, 1, 0},
    {0x76, (uint8_t []){0x00}, 1, 0}, {0x77, (uint8_t []){0x00}, 1, 0},
    {0x78, (uint8_t []){0x00}, 1, 0}, {0x79, (uint8_t []){0x00}, 1, 0},
    {0x7A, (uint8_t []){0x00}, 1, 0}, {0x7B, (uint8_t []){0x00}, 1, 0},
    {0x80, (uint8_t []){0x48}, 1, 0}, {0x81, (uint8_t []){0x00}, 1, 0},
    {0x82, (uint8_t []){0x06}, 1, 0}, {0x83, (uint8_t []){0x02}, 1, 0},
    {0x84, (uint8_t []){0xD6}, 1, 0}, {0x85, (uint8_t []){0x04}, 1, 0},
    {0x86, (uint8_t []){0x00}, 1, 0}, {0x87, (uint8_t []){0x00}, 1, 0},
    {0x88, (uint8_t []){0x48}, 1, 0}, {0x89, (uint8_t []){0x00}, 1, 0},
    {0x8A, (uint8_t []){0x08}, 1, 0}, {0x8B, (uint8_t []){0x02}, 1, 0},
    {0x8C, (uint8_t []){0xD8}, 1, 0}, {0x8D, (uint8_t []){0x04}, 1, 0},
    {0x8E, (uint8_t []){0x00}, 1, 0}, {0x8F, (uint8_t []){0x00}, 1, 0},
    {0x90, (uint8_t []){0x48}, 1, 0}, {0x91, (uint8_t []){0x00}, 1, 0},
    {0x92, (uint8_t []){0x0A}, 1, 0}, {0x93, (uint8_t []){0x02}, 1, 0},
    {0x94, (uint8_t []){0xDA}, 1, 0}, {0x95, (uint8_t []){0x04}, 1, 0},
    {0x96, (uint8_t []){0x00}, 1, 0}, {0x97, (uint8_t []){0x00}, 1, 0},
    {0x98, (uint8_t []){0x48}, 1, 0}, {0x99, (uint8_t []){0x00}, 1, 0},
    {0x9A, (uint8_t []){0x0C}, 1, 0}, {0x9B, (uint8_t []){0x02}, 1, 0},
    {0x9C, (uint8_t []){0xDC}, 1, 0}, {0x9D, (uint8_t []){0x04}, 1, 0},
    {0x9E, (uint8_t []){0x00}, 1, 0}, {0x9F, (uint8_t []){0x00}, 1, 0},
    {0xA0, (uint8_t []){0x48}, 1, 0}, {0xA1, (uint8_t []){0x00}, 1, 0},
    {0xA2, (uint8_t []){0x05}, 1, 0}, {0xA3, (uint8_t []){0x02}, 1, 0},
    {0xA4, (uint8_t []){0xD5}, 1, 0}, {0xA5, (uint8_t []){0x04}, 1, 0},
    {0xA6, (uint8_t []){0x00}, 1, 0}, {0xA7, (uint8_t []){0x00}, 1, 0},
    {0xA8, (uint8_t []){0x48}, 1, 0}, {0xA9, (uint8_t []){0x00}, 1, 0},
    {0xAA, (uint8_t []){0x07}, 1, 0}, {0xAB, (uint8_t []){0x02}, 1, 0},
    {0xAC, (uint8_t []){0xD7}, 1, 0}, {0xAD, (uint8_t []){0x04}, 1, 0},
    {0xAE, (uint8_t []){0x00}, 1, 0}, {0xAF, (uint8_t []){0x00}, 1, 0},
    {0xB0, (uint8_t []){0x48}, 1, 0}, {0xB1, (uint8_t []){0x00}, 1, 0},
    {0xB2, (uint8_t []){0x09}, 1, 0}, {0xB3, (uint8_t []){0x02}, 1, 0},
    {0xB4, (uint8_t []){0xD9}, 1, 0}, {0xB5, (uint8_t []){0x04}, 1, 0},
    {0xB6, (uint8_t []){0x00}, 1, 0}, {0xB7, (uint8_t []){0x00}, 1, 0},
    {0xB8, (uint8_t []){0x48}, 1, 0}, {0xB9, (uint8_t []){0x00}, 1, 0},
    {0xBA, (uint8_t []){0x0B}, 1, 0}, {0xBB, (uint8_t []){0x02}, 1, 0},
    {0xBC, (uint8_t []){0xDB}, 1, 0}, {0xBD, (uint8_t []){0x04}, 1, 0},
    {0xBE, (uint8_t []){0x00}, 1, 0}, {0xBF, (uint8_t []){0x00}, 1, 0},
    {0xC0, (uint8_t []){0x10}, 1, 0}, {0xC1, (uint8_t []){0x47}, 1, 0},
    {0xC2, (uint8_t []){0x56}, 1, 0}, {0xC3, (uint8_t []){0x65}, 1, 0},
    {0xC4, (uint8_t []){0x74}, 1, 0}, {0xC5, (uint8_t []){0x88}, 1, 0},
    {0xC6, (uint8_t []){0x99}, 1, 0}, {0xC7, (uint8_t []){0x01}, 1, 0},
    {0xC8, (uint8_t []){0xBB}, 1, 0}, {0xC9, (uint8_t []){0xAA}, 1, 0},
    {0xD0, (uint8_t []){0x10}, 1, 0}, {0xD1, (uint8_t []){0x47}, 1, 0},
    {0xD2, (uint8_t []){0x56}, 1, 0}, {0xD3, (uint8_t []){0x65}, 1, 0},
    {0xD4, (uint8_t []){0x74}, 1, 0}, {0xD5, (uint8_t []){0x88}, 1, 0},
    {0xD6, (uint8_t []){0x99}, 1, 0}, {0xD7, (uint8_t []){0x01}, 1, 0},
    {0xD8, (uint8_t []){0xBB}, 1, 0}, {0xD9, (uint8_t []){0xAA}, 1, 0},
    {0xF3, (uint8_t []){0x01}, 1, 0}, {0xF0, (uint8_t []){0x00}, 1, 0},
    {0x21, (uint8_t []){}, 0, 0}, {0x11, (uint8_t []){}, 0, 0},
    {0x00, (uint8_t []){}, 0, 120},
};

/* ============================================================
 * Pin Definitions
 * ============================================================ */
#define DISPLAY_WIDTH       360
#define DISPLAY_HEIGHT      360
#define QSPI_HOST_ID        SPI2_HOST
#define QSPI_SCLK           GPIO_NUM_0
#define QSPI_CS             GPIO_NUM_3
#define QSPI_RST            GPIO_NUM_1
#define QSPI_D0             GPIO_NUM_9
#define QSPI_D1             GPIO_NUM_8
#define QSPI_D2             GPIO_NUM_7
#define QSPI_D3             GPIO_NUM_6

#define I2C_SDA_PIN         GPIO_NUM_26
#define I2C_SCL_PIN         GPIO_NUM_27
#define ES8311_ADDR         0x18

#define I2S_MCLK_PIN        GPIO_NUM_25
#define I2S_BCLK_PIN        GPIO_NUM_11
#define I2S_WS_PIN          GPIO_NUM_24
#define I2S_DOUT_PIN        GPIO_NUM_23
#define I2S_DIN_PIN         GPIO_NUM_12

#define PA_CTRL_PIN         GPIO_NUM_5
#define LED_PIN             GPIO_NUM_10
#define BOOT_BTN_PIN        GPIO_NUM_28
#define BACKLIGHT_PIN       GPIO_NUM_2
#define BATTERY_ADC_CHANNEL ADC_CHANNEL_3

#define SAMPLE_RATE         24000

/* ============================================================
 * Globals
 * ============================================================ */
static esp_lcd_panel_handle_t lcd_panel = NULL;
static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t es8311_dev = NULL;
static i2s_chan_handle_t tx_handle = NULL;
static i2s_chan_handle_t rx_handle = NULL;

static int test_number = 0;
static int tests_passed = 0;
static int tests_failed = 0;

// Results stored for final summary on screen
#define MAX_TESTS 12
static const char *test_names[MAX_TESTS];
static bool test_results[MAX_TESTS];
static int total_tests = 0;

/* ============================================================
 * Display Helpers
 * ============================================================ */
static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
    return (c >> 8) | (c << 8);
}

static void display_fill_color(uint16_t color) {
    const int strip_h = 20;
    const int strip_size = DISPLAY_WIDTH * strip_h;
    uint16_t *buf = heap_caps_malloc(strip_size * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (!buf) return;
    for (int i = 0; i < strip_size; i++) buf[i] = color;
    for (int y = 0; y < DISPLAY_HEIGHT; y += strip_h) {
        int h = (DISPLAY_HEIGHT - y) < strip_h ? (DISPLAY_HEIGHT - y) : strip_h;
        esp_lcd_panel_draw_bitmap(lcd_panel, 0, y, DISPLAY_WIDTH, y + h, buf);
    }
    free(buf);
}

static void display_fill_rect(int x0, int y0, int w, int h, uint16_t color) {
    int buf_size = w * h;
    uint16_t *buf = heap_caps_malloc(buf_size * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (!buf) return;
    for (int i = 0; i < buf_size; i++) buf[i] = color;
    esp_lcd_panel_draw_bitmap(lcd_panel, x0, y0, x0 + w, y0 + h, buf);
    free(buf);
}

// Simple 8x8 bitmap font for displaying text on screen
static const uint8_t font8x8[][8] = {
    [' '] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    ['!'] = {0x18,0x18,0x18,0x18,0x18,0x00,0x18,0x00},
    ['-'] = {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00},
    ['.'] = {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00},
    ['/'] = {0x02,0x04,0x08,0x10,0x20,0x40,0x80,0x00},
    ['0'] = {0x3C,0x66,0x6E,0x76,0x66,0x66,0x3C,0x00},
    ['1'] = {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00},
    ['2'] = {0x3C,0x66,0x06,0x0C,0x18,0x30,0x7E,0x00},
    ['3'] = {0x3C,0x66,0x06,0x1C,0x06,0x66,0x3C,0x00},
    ['4'] = {0x0C,0x1C,0x3C,0x6C,0x7E,0x0C,0x0C,0x00},
    ['5'] = {0x7E,0x60,0x7C,0x06,0x06,0x66,0x3C,0x00},
    ['6'] = {0x1C,0x30,0x60,0x7C,0x66,0x66,0x3C,0x00},
    ['7'] = {0x7E,0x06,0x0C,0x18,0x30,0x30,0x30,0x00},
    ['8'] = {0x3C,0x66,0x66,0x3C,0x66,0x66,0x3C,0x00},
    ['9'] = {0x3C,0x66,0x66,0x3E,0x06,0x0C,0x38,0x00},
    [':'] = {0x00,0x18,0x18,0x00,0x18,0x18,0x00,0x00},
    ['A'] = {0x18,0x3C,0x66,0x66,0x7E,0x66,0x66,0x00},
    ['B'] = {0x7C,0x66,0x66,0x7C,0x66,0x66,0x7C,0x00},
    ['C'] = {0x3C,0x66,0x60,0x60,0x60,0x66,0x3C,0x00},
    ['D'] = {0x78,0x6C,0x66,0x66,0x66,0x6C,0x78,0x00},
    ['E'] = {0x7E,0x60,0x60,0x7C,0x60,0x60,0x7E,0x00},
    ['F'] = {0x7E,0x60,0x60,0x7C,0x60,0x60,0x60,0x00},
    ['G'] = {0x3C,0x66,0x60,0x6E,0x66,0x66,0x3E,0x00},
    ['H'] = {0x66,0x66,0x66,0x7E,0x66,0x66,0x66,0x00},
    ['I'] = {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00},
    ['K'] = {0x66,0x6C,0x78,0x70,0x78,0x6C,0x66,0x00},
    ['L'] = {0x60,0x60,0x60,0x60,0x60,0x60,0x7E,0x00},
    ['M'] = {0x63,0x77,0x7F,0x6B,0x63,0x63,0x63,0x00},
    ['N'] = {0x66,0x76,0x7E,0x7E,0x6E,0x66,0x66,0x00},
    ['O'] = {0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00},
    ['P'] = {0x7C,0x66,0x66,0x7C,0x60,0x60,0x60,0x00},
    ['R'] = {0x7C,0x66,0x66,0x7C,0x6C,0x66,0x66,0x00},
    ['S'] = {0x3C,0x66,0x60,0x3C,0x06,0x66,0x3C,0x00},
    ['T'] = {0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x00},
    ['U'] = {0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00},
    ['V'] = {0x66,0x66,0x66,0x66,0x66,0x3C,0x18,0x00},
    ['W'] = {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00},
    ['X'] = {0x66,0x66,0x3C,0x18,0x3C,0x66,0x66,0x00},
    ['Y'] = {0x66,0x66,0x66,0x3C,0x18,0x18,0x18,0x00},
};

static void display_char(int x, int y, char c, uint16_t color, uint16_t bg, int scale) {
    if (c < 0 || c > 127) c = '?';
    const uint8_t *glyph = font8x8[(unsigned char)c];
    if (glyph[0] == 0 && glyph[1] == 0 && glyph[7] == 0 && c != ' ') return; // missing glyph

    int bw = 8 * scale;
    int bh = 8 * scale;
    uint16_t *buf = heap_caps_malloc(bw * bh * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (!buf) return;

    for (int row = 0; row < 8; row++) {
        for (int col = 0; col < 8; col++) {
            uint16_t px = (glyph[row] & (0x80 >> col)) ? color : bg;
            for (int sy = 0; sy < scale; sy++) {
                for (int sx = 0; sx < scale; sx++) {
                    buf[(row * scale + sy) * bw + (col * scale + sx)] = px;
                }
            }
        }
    }
    if (x + bw <= DISPLAY_WIDTH && y + bh <= DISPLAY_HEIGHT) {
        esp_lcd_panel_draw_bitmap(lcd_panel, x, y, x + bw, y + bh, buf);
    }
    free(buf);
}

static void display_text(int x, int y, const char *text, uint16_t color, uint16_t bg, int scale) {
    while (*text) {
        display_char(x, y, *text, color, bg, scale);
        x += 8 * scale;
        text++;
    }
}

// Center text horizontally on screen
static void display_text_center(int y, const char *text, uint16_t color, uint16_t bg, int scale) {
    int len = strlen(text);
    int text_width = len * 8 * scale;
    int x = (DISPLAY_WIDTH - text_width) / 2;
    if (x < 0) x = 0;
    display_text(x, y, text, color, bg, scale);
}

// Safe margins for round 360x360 display
// The inscribed safe rectangle for a circle r=180 is roughly:
// At y offset from center, safe x width = 2*sqrt(r^2 - dy^2)
// For simplicity, use a fixed safe area: x=[50..310], y=[50..310]
#define SAFE_X  50
#define SAFE_Y  50
#define SAFE_W  260
#define SAFE_H  260

static void wait_ms(int ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* ============================================================
 * Test Result Tracking
 * ============================================================ */
static void record_result(const char *name, bool pass) {
    if (total_tests < MAX_TESTS) {
        test_names[total_tests] = name;
        test_results[total_tests] = pass;
        total_tests++;
    }
    if (pass) tests_passed++; else tests_failed++;
    printf("  >>> [%s] %s <<<\n", pass ? "PASS" : "FAIL", name);
}

// Show current test status on screen (centered for round display)
static void display_test_status(const char *test_name, const char *status, uint16_t status_color) {
    uint16_t black = rgb565(0, 0, 0);
    uint16_t white = rgb565(255, 255, 255);
    uint16_t dark_blue = rgb565(0, 0, 80);

    // Clear safe area
    display_fill_rect(SAFE_X, SAFE_Y, SAFE_W, SAFE_H, black);

    // Header centered
    display_text_center(SAFE_Y + 10, "MOJI2 HW TEST", dark_blue, black, 2);

    // Test name centered
    display_text_center(SAFE_Y + 50, test_name, white, black, 2);

    // Status centered
    display_text_center(SAFE_Y + 90, status, status_color, black, 2);

    // Progress bar (within safe area)
    int bar_y = SAFE_Y + SAFE_H - 20;
    display_fill_rect(SAFE_X, bar_y, SAFE_W, 16, rgb565(40, 40, 40));
    int progress = (total_tests * SAFE_W) / 10;
    if (progress > 0) {
        display_fill_rect(SAFE_X, bar_y, progress, 16, rgb565(0, 150, 0));
    }
}

/* ============================================================
 * Display Init (run FIRST)
 * ============================================================ */
static bool init_display(void) {
    // Backlight
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer_cfg);
    ledc_channel_config_t ch_cfg = {
        .gpio_num = BACKLIGHT_PIN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 200,
    };
    ledc_channel_config(&ch_cfg);

    // SPI bus
    const spi_bus_config_t bus_config = ST77916_PANEL_BUS_QSPI_CONFIG(
        QSPI_SCLK, QSPI_D0, QSPI_D1, QSPI_D2, QSPI_D3,
        DISPLAY_WIDTH * 80 * sizeof(uint16_t));
    if (spi_bus_initialize(QSPI_HOST_ID, &bus_config, SPI_DMA_CH_AUTO) != ESP_OK) return false;

    // Panel IO
    esp_lcd_panel_io_handle_t panel_io = NULL;
    esp_lcd_panel_io_spi_config_t io_config = ST77916_PANEL_IO_QSPI_CONFIG(QSPI_CS, NULL, NULL);
    if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)QSPI_HOST_ID, &io_config, &panel_io) != ESP_OK) return false;

    // Panel driver
    st77916_vendor_config_t vendor_config = {
        .init_cmds = lcd_init_cmds,
        .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
        .flags = { .use_qspi_interface = 1 },
    };
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = QSPI_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor_config,
    };
    if (esp_lcd_new_panel_st77916(panel_io, &panel_config, &lcd_panel) != ESP_OK) return false;

    esp_lcd_panel_reset(lcd_panel);
    esp_lcd_panel_init(lcd_panel);
    esp_lcd_panel_disp_on_off(lcd_panel, true);
    return true;
}

/* ============================================================
 * RGB LED (TX1812 via RMT)
 * ============================================================ */
#define LED_RMT_RES_HZ  10000000
#define T0H_TICKS 3
#define T0L_TICKS 9
#define T1H_TICKS 9
#define T1L_TICKS 3
#define RESET_TICKS 500

static rmt_channel_handle_t led_rmt_chan = NULL;
static rmt_encoder_handle_t led_encoder = NULL;

typedef struct {
    rmt_encoder_t base;
    rmt_encoder_t *bytes_encoder;
    rmt_encoder_t *copy_encoder;
    int state;
    rmt_symbol_word_t reset_code;
} led_strip_encoder_t;

static size_t led_encode(rmt_encoder_t *encoder, rmt_channel_handle_t channel,
                         const void *primary_data, size_t data_size, rmt_encode_state_t *ret_state) {
    led_strip_encoder_t *e = __containerof(encoder, led_strip_encoder_t, base);
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    size_t encoded = 0;
    switch (e->state) {
    case 0:
        encoded += e->bytes_encoder->encode(e->bytes_encoder, channel, primary_data, data_size, &session_state);
        if (session_state & RMT_ENCODING_COMPLETE) e->state = 1;
        if (session_state & RMT_ENCODING_MEM_FULL) { *ret_state = (rmt_encode_state_t)RMT_ENCODING_MEM_FULL; return encoded; }
        // fall through
    case 1:
        encoded += e->copy_encoder->encode(e->copy_encoder, channel, &e->reset_code, sizeof(e->reset_code), &session_state);
        if (session_state & RMT_ENCODING_COMPLETE) { e->state = RMT_ENCODING_RESET; *ret_state = (rmt_encode_state_t)RMT_ENCODING_COMPLETE; }
        if (session_state & RMT_ENCODING_MEM_FULL) { *ret_state = (rmt_encode_state_t)RMT_ENCODING_MEM_FULL; }
        return encoded;
    }
    return encoded;
}

static esp_err_t led_reset_enc(rmt_encoder_t *encoder) {
    led_strip_encoder_t *e = __containerof(encoder, led_strip_encoder_t, base);
    rmt_encoder_reset(e->bytes_encoder); rmt_encoder_reset(e->copy_encoder);
    e->state = RMT_ENCODING_RESET; return ESP_OK;
}

static esp_err_t led_del_enc(rmt_encoder_t *encoder) {
    led_strip_encoder_t *e = __containerof(encoder, led_strip_encoder_t, base);
    rmt_del_encoder(e->bytes_encoder); rmt_del_encoder(e->copy_encoder);
    free(e); return ESP_OK;
}

static void led_init(void) {
    rmt_tx_channel_config_t tx_cfg = { .gpio_num = LED_PIN, .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = LED_RMT_RES_HZ, .mem_block_symbols = 64, .trans_queue_depth = 4 };
    rmt_new_tx_channel(&tx_cfg, &led_rmt_chan);

    led_strip_encoder_t *enc = calloc(1, sizeof(led_strip_encoder_t));
    enc->base.encode = led_encode; enc->base.reset = led_reset_enc; enc->base.del = led_del_enc;
    rmt_bytes_encoder_config_t bytes_cfg = {
        .bit0 = { .duration0 = T0H_TICKS, .level0 = 1, .duration1 = T0L_TICKS, .level1 = 0 },
        .bit1 = { .duration0 = T1H_TICKS, .level0 = 1, .duration1 = T1L_TICKS, .level1 = 0 },
        .flags.msb_first = 1,
    };
    rmt_new_bytes_encoder(&bytes_cfg, &enc->bytes_encoder);
    rmt_copy_encoder_config_t copy_cfg = {};
    rmt_new_copy_encoder(&copy_cfg, &enc->copy_encoder);
    enc->reset_code = (rmt_symbol_word_t){ .duration0 = RESET_TICKS, .level0 = 0, .duration1 = RESET_TICKS, .level1 = 0 };
    led_encoder = &enc->base;
    rmt_enable(led_rmt_chan);
}

static void led_set_color(uint8_t r, uint8_t g, uint8_t b) {
    uint8_t grb[3] = { g, r, b };
    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    rmt_transmit(led_rmt_chan, led_encoder, grb, sizeof(grb), &tx_cfg);
    rmt_tx_wait_all_done(led_rmt_chan, portMAX_DELAY);
}

static void led_cleanup(void) {
    if (led_rmt_chan) { rmt_disable(led_rmt_chan); rmt_del_channel(led_rmt_chan); led_rmt_chan = NULL; }
    if (led_encoder) { rmt_del_encoder(led_encoder); led_encoder = NULL; }
}

/* ============================================================
 * ES8311 Helpers
 * ============================================================ */
static void es8311_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    if (es8311_dev) i2c_master_transmit(es8311_dev, buf, 2, 100);
}

static uint8_t es8311_read_reg(uint8_t reg) {
    uint8_t val = 0xFF;
    if (es8311_dev) i2c_master_transmit_receive(es8311_dev, &reg, 1, &val, 1, 100);
    return val;
}

/* ============================================================
 * TESTS
 * ============================================================ */

static void test_display_colors(void) {
    display_test_status("DISPLAY", "COLOR TEST...", rgb565(255, 255, 0));
    printf("  TEST: Display color fill\n");

    struct { const char *name; uint8_t r, g, b; } colors[] = {
        {"RED",255,0,0}, {"GREEN",0,255,0}, {"BLUE",0,0,255},
        {"WHITE",255,255,255}, {"YELLOW",255,255,0}, {"CYAN",0,255,255},
        {"MAGENTA",255,0,255}, {"BLACK",0,0,0},
    };
    for (int i = 0; i < 8; i++) {
        display_fill_color(rgb565(colors[i].r, colors[i].g, colors[i].b));
        printf("  Fill: %s\n", colors[i].name);
        wait_ms(700);
    }

    // Checkerboard
    uint16_t white = rgb565(255,255,255), black = rgb565(0,0,0);
    const int sh = 10;
    uint16_t *buf = heap_caps_malloc(DISPLAY_WIDTH * sh * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (buf) {
        for (int y = 0; y < DISPLAY_HEIGHT; y += sh) {
            int h = (DISPLAY_HEIGHT - y) < sh ? (DISPLAY_HEIGHT - y) : sh;
            for (int r = 0; r < h; r++)
                for (int x = 0; x < DISPLAY_WIDTH; x++)
                    buf[r * DISPLAY_WIDTH + x] = (((x/30) + ((y+r)/30)) % 2) ? white : black;
            esp_lcd_panel_draw_bitmap(lcd_panel, 0, y, DISPLAY_WIDTH, y + h, buf);
        }
        free(buf);
        wait_ms(1500);
    }

    record_result("DISPLAY", true);
}

static void test_i2c_scan(void) {
    display_test_status("I2C SCAN", "SCANNING...", rgb565(255, 255, 0));
    printf("  TEST: I2C scan\n");

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0, .sda_io_num = I2C_SDA_PIN, .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, &i2c_bus) != ESP_OK) {
        display_test_status("I2C SCAN", "BUS INIT FAIL", rgb565(255, 0, 0));
        record_result("I2C BUS", false);
        return;
    }

    // Scan all addresses and show on display
    uint16_t black = rgb565(0, 0, 0);
    uint16_t white = rgb565(255, 255, 255);
    uint16_t green = rgb565(0, 255, 0);
    uint16_t red = rgb565(255, 0, 0);
    uint16_t yellow = rgb565(255, 255, 0);
    uint16_t dark = rgb565(0, 0, 60);

    display_fill_color(dark);
    display_text_center(SAFE_Y + 5, "I2C BUS SCAN", white, dark, 3);
    display_text_center(SAFE_Y + 40, "SDA:26 SCL:27", yellow, dark, 2);

    bool found_es8311 = false;
    int found_count = 0;
    int y_pos = SAFE_Y + 75;

    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        esp_err_t err = i2c_master_probe(i2c_bus, addr, 50);
        if (err == ESP_OK) {
            found_count++;
            char msg[32];
            bool is_es8311 = (addr == ES8311_ADDR);
            if (is_es8311) {
                found_es8311 = true;
                snprintf(msg, sizeof(msg), "0x%02X  ES8311", addr);
            } else {
                snprintf(msg, sizeof(msg), "0x%02X  UNKNOWN", addr);
            }
            printf("  Found: 0x%02X%s\n", addr, is_es8311 ? " (ES8311)" : "");
            display_text_center(y_pos, msg, is_es8311 ? green : yellow, dark, 2);
            y_pos += 25;
            if (y_pos > SAFE_Y + SAFE_H - 60) break; // don't overflow
        }
    }

    if (found_count == 0) {
        display_text_center(y_pos, "NO DEVICES!", red, dark, 2);
    }

    // Summary
    char summary[32];
    snprintf(summary, sizeof(summary), "FOUND %d DEVICE%s", found_count, found_count != 1 ? "S" : "");
    display_text_center(SAFE_Y + SAFE_H - 55, summary, white, dark, 2);

    if (found_es8311) {
        display_text_center(SAFE_Y + SAFE_H - 30, "ES8311 OK 0x18", green, dark, 2);
        i2c_device_config_t dev_cfg = { .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = ES8311_ADDR, .scl_speed_hz = 100000 };
        i2c_master_bus_add_device(i2c_bus, &dev_cfg, &es8311_dev);
    } else {
        display_text_center(SAFE_Y + SAFE_H - 30, "ES8311 MISSING!", red, dark, 2);
    }

    record_result("ES8311 I2C", found_es8311);
    wait_ms(3000);
}

static void test_es8311_regs(void) {
    display_test_status("ES8311 REGS", "READING...", rgb565(255, 255, 0));

    if (!es8311_dev) {
        display_test_status("ES8311 REGS", "SKIP-NO CHIP", rgb565(255, 100, 0));
        record_result("ES8311 REGS", false);
        wait_ms(1000);
        return;
    }

    uint8_t id1 = es8311_read_reg(0xFD);
    uint8_t id2 = es8311_read_reg(0xFE);
    bool ok = (id1 != 0xFF && id1 != 0x00);
    char msg[32];
    snprintf(msg, sizeof(msg), "ID: %02X %02X %s", id1, id2, ok ? "OK" : "BAD");
    display_test_status("ES8311 REGS", msg, ok ? rgb565(0, 255, 0) : rgb565(255, 0, 0));
    record_result("ES8311 REGS", ok);
    wait_ms(1500);
}

static void test_speaker(void) {
    uint16_t dark = rgb565(0, 0, 60);
    uint16_t white = rgb565(255, 255, 255);
    uint16_t yellow = rgb565(255, 255, 0);
    uint16_t green = rgb565(0, 255, 0);
    uint16_t red = rgb565(255, 0, 0);
    uint16_t cyan = rgb565(0, 255, 255);

    display_fill_color(dark);
    display_text_center(SAFE_Y + 5, "SPEAKER TEST", white, dark, 3);

    if (!es8311_dev) {
        display_text_center(SAFE_Y + 60, "SKIP-NO CODEC", red, dark, 2);
        record_result("SPEAKER", false);
        wait_ms(2000);
        return;
    }

    int line_y = SAFE_Y + 40;
    const int line_h = 24;

    // Step 1: PA amplifier
    display_text_center(line_y, "1 PA AMP GPIO5", yellow, dark, 2);
    gpio_config_t pa_cfg = { .pin_bit_mask = (1ULL << PA_CTRL_PIN), .mode = GPIO_MODE_INPUT_OUTPUT };
    gpio_config(&pa_cfg);
    gpio_set_level(PA_CTRL_PIN, 1);
    wait_ms(10);
    int pa_level = gpio_get_level(PA_CTRL_PIN);
    char msg[40];
    snprintf(msg, sizeof(msg), "PA:%d %s", pa_level, pa_level ? "ON" : "OFF!");
    line_y += line_h;
    display_text_center(line_y, msg, pa_level ? green : red, dark, 2);
    printf("  PA CTRL GPIO5 = %d\n", pa_level);

    // Step 2: I2S init
    line_y += line_h;
    display_text_center(line_y, "2 I2S INIT", yellow, dark, 2);
    i2s_chan_config_t chan_cfg = { .id = I2S_NUM_0, .role = I2S_ROLE_MASTER,
        .dma_desc_num = 6, .dma_frame_num = 240, .auto_clear_after_cb = true };
    esp_err_t i2s_err = i2s_new_channel(&chan_cfg, &tx_handle, &rx_handle);
    i2s_std_config_t std_cfg = {
        .clk_cfg = { .sample_rate_hz = SAMPLE_RATE, .clk_src = I2S_CLK_SRC_DEFAULT, .mclk_multiple = I2S_MCLK_MULTIPLE_256 },
        .slot_cfg = { .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT, .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_STEREO, .slot_mask = I2S_STD_SLOT_BOTH,
            .ws_width = I2S_DATA_BIT_WIDTH_16BIT, .ws_pol = false, .bit_shift = true },
        .gpio_cfg = { .mclk = I2S_MCLK_PIN, .bclk = I2S_BCLK_PIN, .ws = I2S_WS_PIN,
            .dout = I2S_DOUT_PIN, .din = I2S_DIN_PIN, .invert_flags = {false, false, false} },
    };
    i2s_channel_init_std_mode(tx_handle, &std_cfg);
    i2s_channel_init_std_mode(rx_handle, &std_cfg);
    i2s_channel_enable(tx_handle);
    i2s_channel_enable(rx_handle);
    snprintf(msg, sizeof(msg), "I2S: %s", i2s_err == ESP_OK ? "OK" : "FAIL");
    line_y += line_h;
    display_text_center(line_y, msg, i2s_err == ESP_OK ? green : red, dark, 2);
    printf("  I2S init: %s\n", esp_err_to_name(i2s_err));

    // Step 3: ES8311 codec init (matches real esp_codec_dev driver)
    line_y += line_h;
    display_text_center(line_y, "3 CODEC INIT", yellow, dark, 2);

    // Phase 1: Open (from es8311_open)
    es8311_write_reg(0x0D, 0xFA);           // System power setup
    es8311_write_reg(0x44, 0x08);           // GPIO: enhance I2C noise immunity
    es8311_write_reg(0x44, 0x08);           // Write twice for reliability
    es8311_write_reg(0x01, 0x30);           // CLK: slave mode, MCLK on
    es8311_write_reg(0x02, 0x00);           // CLK div reset
    es8311_write_reg(0x03, 0x10);           // ADC osr
    es8311_write_reg(0x16, 0x24);           // ADC config
    es8311_write_reg(0x04, 0x10);           // DAC osr
    es8311_write_reg(0x05, 0x00);           // CLK div for ADC/DAC
    es8311_write_reg(0x0B, 0x00);           // System
    es8311_write_reg(0x0C, 0x00);           // System
    es8311_write_reg(0x10, 0x1F);           // System: analog setup
    es8311_write_reg(0x11, 0x7F);           // System: analog setup
    es8311_write_reg(0x00, 0x80);           // Reset: slave mode, chip power on
    // Set slave mode
    es8311_write_reg(0x00, 0x80);           // Slave mode (bit6=0)
    // Clock source: MCLK from external, no invert
    es8311_write_reg(0x01, 0x3F);           // MCLK from pad, all clocks on
    // SCLK: no invert
    es8311_write_reg(0x06, 0x03);           // BCLK div=4 for 24kHz
    es8311_write_reg(0x13, 0x10);           // System analog ref
    es8311_write_reg(0x1B, 0x0A);           // ADC HPF
    es8311_write_reg(0x1C, 0x6A);           // ADC EQ/HPF
    es8311_write_reg(0x44, 0x58);           // DAC ref to ADC (for 2ch recording)

    // Phase 2: Set sample format (from es8311_set_fs, 16bit I2S, 24kHz)
    // I2S 16-bit normal format
    es8311_write_reg(0x09, 0x0C);           // SDP in: I2S 16bit
    es8311_write_reg(0x0A, 0x0C);           // SDP out: I2S 16bit

    // Clock coefficients for 24kHz, MCLK=256*24000=6144000Hz
    // From coeff table: pre_div=1, pre_multi=1, adc_div=1, dac_div=1
    //   fs_mode=0, lrck_h=0, lrck_l=0xFF, bclk_div=4, adc_osr=0x10, dac_osr=0x10
    es8311_write_reg(0x02, 0x00);           // pre_div=1, pre_multi=x1
    es8311_write_reg(0x05, 0x00);           // adc_div=1, dac_div=1
    es8311_write_reg(0x03, 0x10);           // fs_mode=single, adc_osr
    es8311_write_reg(0x04, 0x10);           // dac_osr
    es8311_write_reg(0x07, 0x00);           // lrck_h
    es8311_write_reg(0x08, 0xFF);           // lrck_l
    es8311_write_reg(0x06, 0x03);           // bclk_div=4 (value 3 = div by 4)

    // Phase 3: Start / Enable (from es8311_start + es8311_enable)
    es8311_write_reg(0x00, 0x80);           // Reset reg: slave, powered
    es8311_write_reg(0x01, 0x3F);           // CLK: MCLK from pin
    es8311_write_reg(0x09, 0x0C);           // SDP in: unmute DAC
    es8311_write_reg(0x0A, 0x0C);           // SDP out: unmute ADC
    es8311_write_reg(0x17, 0xBF);           // ADC volume
    es8311_write_reg(0x0E, 0x02);           // System power: DAC power up
    es8311_write_reg(0x12, 0x00);           // Enable DAC
    es8311_write_reg(0x14, 0x1A);           // Analog PGA gain, no DMIC
    es8311_write_reg(0x0D, 0x01);           // System power up
    es8311_write_reg(0x15, 0x40);           // ADC ramp rate
    es8311_write_reg(0x37, 0x08);           // DAC ramp rate
    es8311_write_reg(0x45, 0x00);           // GP control

    // Unmute DAC + set volume
    es8311_write_reg(0x31, 0x00);           // DAC unmute
    es8311_write_reg(0x32, 0xBF);           // DAC volume (near max)

    uint8_t reg00 = es8311_read_reg(0x00);
    uint8_t reg01 = es8311_read_reg(0x01);
    uint8_t reg0D = es8311_read_reg(0x0D);
    uint8_t reg0B = es8311_read_reg(0x0B);
    uint8_t reg32 = es8311_read_reg(0x32);

    line_y += line_h;
    snprintf(msg, sizeof(msg), "R00:%02X R01:%02X", reg00, reg01);
    display_text_center(line_y, msg, cyan, dark, 2);
    line_y += line_h;
    snprintf(msg, sizeof(msg), "R0D:%02X 0B:%02X", reg0D, reg0B);
    display_text_center(line_y, msg, cyan, dark, 2);
    line_y += line_h;
    snprintf(msg, sizeof(msg), "VOL R32:%02X", reg32);
    display_text_center(line_y, msg, cyan, dark, 2);

    printf("  ES8311 regs: 00=%02X 01=%02X 0D=%02X 0B=%02X 32=%02X\n",
           reg00, reg01, reg0D, reg0B, reg32);

    // Step 4: Play tone
    line_y += line_h;
    display_text_center(line_y, "4 PLAYING 1KHZ", yellow, dark, 2);
    printf("  Playing 1kHz tone...\n");

    int16_t stereo[240 * 2];
    size_t bw = 0;
    for (int off = 0; off < SAMPLE_RATE * 3; off += 240) {
        for (int i = 0; i < 240; i++) {
            int16_t s = (int16_t)(28000 * sinf(2.0f * 3.14159f * 1000.0f * (off + i) / SAMPLE_RATE));
            stereo[i*2] = s; stereo[i*2+1] = s;
        }
        i2s_channel_write(tx_handle, stereo, sizeof(stereo), &bw, portMAX_DELAY);
    }

    wait_ms(200);
    gpio_set_level(PA_CTRL_PIN, 0);

    line_y += line_h;
    display_text_center(line_y, "HEAR IT? BTN:YES", white, dark, 2);

    gpio_config_t btn_cfg = { .pin_bit_mask = (1ULL << BOOT_BTN_PIN),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&btn_cfg);

    bool heard = false;
    for (int i = 0; i < 800; i++) { // 8 second wait
        if (gpio_get_level(BOOT_BTN_PIN) == 0) {
            heard = true;
            while (gpio_get_level(BOOT_BTN_PIN) == 0) wait_ms(10);
            break;
        }
        wait_ms(10);
    }

    line_y += line_h;
    display_text_center(line_y, heard ? "SPEAKER: PASS" : "NO SOUND",
                 heard ? green : red, dark, 2);
    record_result("SPEAKER", heard);
    wait_ms(2000);
}

static void test_microphone(void) {
    uint16_t dark = rgb565(0, 0, 60);
    uint16_t white = rgb565(255, 255, 255);
    uint16_t yellow = rgb565(255, 255, 0);
    uint16_t green = rgb565(0, 255, 0);
    uint16_t red = rgb565(255, 0, 0);
    uint16_t cyan = rgb565(0, 255, 255);

    display_fill_color(dark);
    display_text_center(SAFE_Y + 5, "MIC TEST", white, dark, 3);

    if (!es8311_dev || !rx_handle) {
        display_text_center(SAFE_Y + 60, "SKIP-NO CODEC", red, dark, 2);
        record_result("MICROPHONE", false);
        wait_ms(2000);
        return;
    }

    // ADC config
    es8311_write_reg(0x17, 0xBF);  // ADC volume
    es8311_write_reg(0x14, 0x1A);  // Analog PGA gain

    // Allocate recording buffer (mono, 3 seconds)
    const int rec_samples = SAMPLE_RATE * 3;
    int16_t *rec_buf = heap_caps_malloc(rec_samples * sizeof(int16_t), MALLOC_CAP_DEFAULT);
    if (!rec_buf) {
        display_text_center(SAFE_Y + 60, "NO MEMORY!", red, dark, 2);
        record_result("MICROPHONE", false);
        wait_ms(2000);
        return;
    }

    // Record 3 seconds
    display_text_center(SAFE_Y + 50, "SPEAK NOW!", yellow, dark, 3);
    display_text_center(SAFE_Y + 90, "RECORDING 3S...", cyan, dark, 2);

    int16_t stereo_chunk[240 * 2];
    size_t br = 0;
    int recorded = 0;
    int32_t peak = 0;

    while (recorded < rec_samples) {
        int to_read = 240;
        if (recorded + to_read > rec_samples)
            to_read = rec_samples - recorded;
        i2s_channel_read(rx_handle, stereo_chunk, to_read * 2 * sizeof(int16_t), &br, portMAX_DELAY);
        int got = br / (2 * sizeof(int16_t));
        for (int i = 0; i < got && recorded < rec_samples; i++) {
            int16_t sample = stereo_chunk[i * 2];
            rec_buf[recorded++] = sample;
            int32_t v = sample < 0 ? -sample : sample;
            if (v > peak) peak = v;
        }
        // Show live level bar
        if (recorded % (SAMPLE_RATE / 4) < 240) {
            int bar_w = (int)((peak * SAFE_W) / 32768);
            if (bar_w > SAFE_W) bar_w = SAFE_W;
            display_fill_rect(SAFE_X, SAFE_Y + 120, SAFE_W, 16, rgb565(40, 40, 40));
            if (bar_w > 0)
                display_fill_rect(SAFE_X, SAFE_Y + 120, bar_w, 16, green);
        }
    }

    // Show result
    char msg[32];
    bool ok = peak > 100;
    snprintf(msg, sizeof(msg), "PEAK: %ld", (long)peak);
    display_text_center(SAFE_Y + 150, msg, ok ? green : red, dark, 2);
    display_text_center(SAFE_Y + 175, ok ? "MIC OK" : "MIC SILENT!", ok ? green : red, dark, 2);
    printf("  Mic peak: %ld\n", (long)peak);

    // Playback the recording through speaker
    display_text_center(SAFE_Y + 210, "PLAYING BACK...", yellow, dark, 2);
    printf("  Playing back recording...\n");

    gpio_set_level(PA_CTRL_PIN, 1);
    wait_ms(50);

    int16_t stereo_out[240 * 2];
    size_t bw = 0;
    for (int offset = 0; offset < rec_samples; offset += 240) {
        int n = (rec_samples - offset) < 240 ? (rec_samples - offset) : 240;
        for (int i = 0; i < n; i++) {
            stereo_out[i * 2] = rec_buf[offset + i];
            stereo_out[i * 2 + 1] = rec_buf[offset + i];
        }
        i2s_channel_write(tx_handle, stereo_out, n * 2 * sizeof(int16_t), &bw, portMAX_DELAY);
    }

    // Flush with silence
    memset(stereo_out, 0, sizeof(stereo_out));
    i2s_channel_write(tx_handle, stereo_out, sizeof(stereo_out), &bw, portMAX_DELAY);
    wait_ms(100);
    gpio_set_level(PA_CTRL_PIN, 0);

    free(rec_buf);

    display_text_center(SAFE_Y + 240, "HEAR PLAYBACK?", white, dark, 2);

    // Wait for button = heard it
    gpio_config_t btn_cfg = { .pin_bit_mask = (1ULL << BOOT_BTN_PIN),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&btn_cfg);

    bool heard = false;
    for (int i = 0; i < 800; i++) { // 8 second wait
        if (gpio_get_level(BOOT_BTN_PIN) == 0) {
            heard = true;
            while (gpio_get_level(BOOT_BTN_PIN) == 0) wait_ms(10);
            break;
        }
        wait_ms(10);
    }

    display_fill_rect(SAFE_X, SAFE_Y + 240, SAFE_W, 20, dark);
    display_text_center(SAFE_Y + 240, heard ? "MIC: PASS" : "MIC: NO PLAYBACK",
                 heard ? green : red, dark, 2);
    record_result("MICROPHONE", ok && heard);
    wait_ms(2000);
}

static void test_led_colors(void) {
    display_test_status("RGB LED", "CYCLING...", rgb565(255, 255, 0));
    led_init();

    struct { uint8_t r, g, b; } colors[] = {
        {255,0,0},{0,255,0},{0,0,255},{255,255,0},{0,255,255},{255,0,255},{255,255,255}
    };
    for (int i = 0; i < 7; i++) {
        led_set_color(colors[i].r, colors[i].g, colors[i].b);
        wait_ms(500);
    }
    // Rainbow
    for (int hue = 0; hue < 360; hue += 5) {
        int h = hue / 60, f = hue % 60;
        uint8_t t = (255 * f) / 60, q = 255 - t;
        uint8_t r=0,g=0,b=0;
        switch(h) {
            case 0: r=255; g=t; break;   case 1: r=q; g=255; break;
            case 2: g=255; b=t; break;    case 3: g=q; b=255; break;
            case 4: r=t; b=255; break;    case 5: r=255; b=q; break;
        }
        led_set_color(r, g, b);
        wait_ms(15);
    }
    led_set_color(0, 0, 0);
    led_cleanup();

    display_test_status("RGB LED", "DONE-CHECK LED", rgb565(0, 255, 0));
    record_result("RGB LED", true);
    wait_ms(1500);
}

static void test_button(void) {
    display_test_status("BUTTON", "PRESS BOOT 15S", rgb565(255, 255, 0));
    printf("  TEST: Button - press within 15s\n");

    gpio_config_t btn_cfg = { .pin_bit_mask = (1ULL << BOOT_BTN_PIN),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&btn_cfg);

    bool pressed = false;
    for (int i = 0; i < 1500 && !pressed; i++) {
        if (gpio_get_level(BOOT_BTN_PIN) == 0) {
            pressed = true;
            display_test_status("BUTTON", "PRESS DETECTED!", rgb565(0, 255, 0));
            while (gpio_get_level(BOOT_BTN_PIN) == 0) wait_ms(10);
        }
        // Update countdown on screen every second
        if (i % 100 == 0) {
            char msg[32];
            snprintf(msg, sizeof(msg), "PRESS BOOT %dS", 15 - i/100);
            display_test_status("BUTTON", msg, rgb565(255, 255, 0));
        }
        wait_ms(10);
    }

    if (!pressed) display_test_status("BUTTON", "TIMEOUT!", rgb565(255, 0, 0));
    record_result("BUTTON", pressed);
    wait_ms(1000);
}

static void test_battery_adc(void) {
    display_test_status("BATTERY ADC", "READING...", rgb565(255, 255, 0));

    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&unit_cfg, &adc_handle) != ESP_OK) {
        record_result("BATTERY ADC", false); return;
    }
    adc_oneshot_chan_cfg_t chan_cfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    adc_oneshot_config_channel(adc_handle, BATTERY_ADC_CHANNEL, &chan_cfg);

    int total = 0;
    for (int i = 0; i < 10; i++) {
        int raw = 0;
        adc_oneshot_read(adc_handle, BATTERY_ADC_CHANNEL, &raw);
        total += raw; wait_ms(10);
    }
    int avg = total / 10;
    float bat_v = (float)avg / 4095.0f * 3.3f * 2.0f;

    char msg[32];
    snprintf(msg, sizeof(msg), "%.1fV RAW:%d", bat_v, avg);
    bool ok = avg > 100;
    display_test_status("BATTERY ADC", msg, ok ? rgb565(0, 255, 0) : rgb565(255, 100, 0));
    record_result("BATTERY ADC", ok);
    adc_oneshot_del_unit(adc_handle);
    wait_ms(1500);
}

static void test_pa_ctrl(void) {
    display_test_status("PA CTRL", "TESTING GPIO5", rgb565(255, 255, 0));

    gpio_config_t pa_cfg = { .pin_bit_mask = (1ULL << PA_CTRL_PIN), .mode = GPIO_MODE_INPUT_OUTPUT };
    gpio_config(&pa_cfg);
    gpio_set_level(PA_CTRL_PIN, 1); wait_ms(10);
    int hi = gpio_get_level(PA_CTRL_PIN);
    gpio_set_level(PA_CTRL_PIN, 0); wait_ms(10);
    int lo = gpio_get_level(PA_CTRL_PIN);

    bool ok = (hi == 1 && lo == 0);
    char msg[32];
    snprintf(msg, sizeof(msg), "H:%d L:%d %s", hi, lo, ok ? "OK" : "FAIL");
    display_test_status("PA CTRL", msg, ok ? rgb565(0, 255, 0) : rgb565(255, 0, 0));
    record_result("PA CTRL", ok);
    wait_ms(1500);
}

/* ============================================================
 * Final Summary Screen
 * ============================================================ */
static void display_summary(void) {
    uint16_t black = rgb565(0, 0, 0);
    uint16_t white = rgb565(255, 255, 255);
    uint16_t green = rgb565(0, 220, 0);
    uint16_t red = rgb565(255, 0, 0);
    uint16_t dark = rgb565(20, 20, 40);

    display_fill_color(dark);

    // Title centered
    display_text_center(SAFE_Y + 5, "TEST RESULTS", white, dark, 3);

    // Results list centered
    int y = SAFE_Y + 45;
    for (int i = 0; i < total_tests && i < MAX_TESTS; i++) {
        uint16_t color = test_results[i] ? green : red;
        const char *status = test_results[i] ? "PASS" : "FAIL";

        char line[32];
        snprintf(line, sizeof(line), "%s %s", status, test_names[i]);
        display_text_center(y, line, color, dark, 2);
        y += 22;

        if (y > SAFE_Y + SAFE_H - 40) break;
    }

    // Summary at bottom of safe area
    y = SAFE_Y + SAFE_H - 30;
    if (tests_failed == 0) {
        display_fill_rect(SAFE_X, y - 5, SAFE_W, 30, green);
        display_text_center(y, "ALL PASSED!", black, green, 2);
    } else {
        display_fill_rect(SAFE_X, y - 5, SAFE_W, 30, red);
        char msg[32];
        snprintf(msg, sizeof(msg), "%d FAILED", tests_failed);
        display_text_center(y, msg, white, red, 2);
    }
}

/* ============================================================
 * Main
 * ============================================================ */
void app_main(void) {
    printf("\n############################################\n");
    printf("#  Movecall Moji2 ESP32-C5 Hardware Test   #\n");
    printf("#  Results shown on display                #\n");
    printf("############################################\n\n");

    // Init display FIRST
    if (!init_display()) {
        printf("FATAL: Display init failed!\n");
        while (1) wait_ms(1000);
    }

    display_fill_color(rgb565(0, 0, 60));
    display_text_center(150, "MOJI2 HW TEST", rgb565(255, 255, 255), rgb565(0, 0, 60), 3);
    display_text_center(190, "STARTING...", rgb565(200, 200, 0), rgb565(0, 0, 60), 2);
    wait_ms(2000);

    // Run tests - results shown on display
    test_display_colors();
    test_i2c_scan();
    test_es8311_regs();
    test_speaker();
    test_microphone();
    test_led_colors();
    test_button();
    test_battery_adc();
    test_pa_ctrl();

    // Cleanup I2S
    if (tx_handle) { i2s_channel_disable(tx_handle); i2s_del_channel(tx_handle); }
    if (rx_handle) { i2s_channel_disable(rx_handle); i2s_del_channel(rx_handle); }

    // Show final summary on screen
    display_summary();

    printf("\n  PASSED: %d  FAILED: %d\n", tests_passed, tests_failed);
    printf("  Results shown on display. Reboot to run again.\n");

    while (1) wait_ms(10000);
}
