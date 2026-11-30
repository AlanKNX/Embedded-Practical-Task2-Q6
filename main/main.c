#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_err.h"

/* ---------- Config ---------- */
/* ---------- Config ---------- */
#define PIN_LED1         GPIO_NUM_5   // Red    - Task 1 (Pump A, pad D3)
#define PIN_LED2         GPIO_NUM_3   // Green  - Task 2 (Pump B, pad D1)
#define PIN_LED3         GPIO_NUM_4   // Yellow - Task 3 (Pump C, pad D2)
#define PIN_SW1          GPIO_NUM_20  // Switch 1 (pad D7)
#define PIN_SW2          GPIO_NUM_21  // Switch 2 (pad D6)
#define SW_PRESSED_LEVEL 0            // 0 = switch connects pin to GND, 1 = connects pin to 3V3
#define DEBUG_SWITCH     1            // 1 = print raw switch levels on every change
#define PIN_SDA          8            // OLED SDA (pad D8)
#define PIN_SCL          9            // OLED SCL (pad D9)           // OLED SCL (pad D9)
#define OLED_ADDR        0x3C
#define OLED_W           128
#define OLED_H           32
#define COLS             21           // 21 characters of 6 px = 126 px
#define LINES            4            // 4 lines of 8 px = 32 px

#define PUMP_RUN_MS      5000         // every pump runs 5 s
#define DEBOUNCE_MS      50           // switch debounce
#define REFUSE_SHOW_MS   2000         // how long "No Action Taken" stays visible
#define PRIO_SWITCH      4
#define PRIO_PUMP        3
#define PRIO_DISPLAY     2
#define PRIO_DEBUG       1

// Delay of at least 1 tick, so a short delay never becomes 0 ticks (busy loop).
static inline void delay_ms(uint32_t ms) {
    TickType_t t = pdMS_TO_TICKS(ms);
    vTaskDelay(t ? t : 1);
}

/* ---------- 5x7 font, ASCII 32..126 (one byte per column, bit0 = top) ---------- */
static const uint8_t FONT5X7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x08,0x07,0x03,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x80,0x70,0x30,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x00,0x60,0x60,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x72,0x49,0x49,0x49,0x46},{0x21,0x41,0x49,0x4D,0x33},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},
    {0x36,0x49,0x49,0x49,0x36},{0x46,0x49,0x49,0x29,0x1E},{0x00,0x00,0x14,0x00,0x00},{0x00,0x40,0x34,0x00,0x00},
    {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
    {0x3E,0x41,0x5D,0x59,0x4E},{0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x41,0x51,0x73},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x26,0x49,0x49,0x49,0x32},
    {0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x03,0x07,0x08,0x00},{0x20,0x54,0x54,0x78,0x40},{0x7F,0x28,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x28},
    {0x38,0x44,0x44,0x28,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x00,0x08,0x7E,0x09,0x02},{0x18,0xA4,0xA4,0x9C,0x78},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x40,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x78,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0xFC,0x18,0x24,0x24,0x18},{0x18,0x24,0x24,0x18,0xFC},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x24},
    {0x04,0x04,0x3F,0x44,0x24},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x4C,0x90,0x90,0x90,0x7C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x77,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x02,0x01,0x02,0x04,0x02},
};

/* ---------- OLED (SSD1306 128x32), only display_task writes to it ---------- */
static i2c_master_dev_handle_t oled;
static uint8_t fb[OLED_W * OLED_H / 8];
static uint8_t tx[1 + OLED_W * OLED_H / 8];

static void oled_init(i2c_master_bus_handle_t bus) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = OLED_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &oled));

    static const uint8_t init_seq[] = {
        0x00,
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02,
        0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
        0x2E,
        0x21, 0x00, OLED_W - 1,            // column window, set once
        0x22, 0x00, (OLED_H / 8) - 1,      // page window, set once
        0xAF,
    };
    ESP_ERROR_CHECK(i2c_master_transmit(oled, init_seq, sizeof(init_seq), 100));
}

static void oled_flush(void) {
    tx[0] = 0x40;
    memcpy(&tx[1], fb, sizeof(fb));
    i2c_master_transmit(oled, tx, sizeof(tx), 100);
}

// Text line = one OLED page (8 px). Glyph columns map straight onto page bytes.
static void put_text_at(int line, int x, const char *text) {
    if (line < 0 || line >= LINES) return;
    for (const char *p = text; *p && x + 5 <= OLED_W; p++, x += 6) {
        char c = *p;
        if (c < 32 || c > 126) c = '?';
        memcpy(&fb[line * OLED_W + x], FONT5X7[c - 32], 5);
    }
}

// Word-wrap text over several lines. Returns the next free line.
static int put_wrapped(int line, const char *text) {
    char buf[COLS + 1];
    int n = 0;
    const char *p = text;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        const char *e = p;
        while (*e && *e != ' ') e++;
        int wl = (int)(e - p);
        if (wl > COLS) wl = COLS;
        if (n > 0 && n + 1 + wl > COLS) {          // word does not fit: emit this line
            buf[n] = '\0';
            put_text_at(line, 0, buf);
            line++; n = 0;
        }
        if (n > 0) buf[n++] = ' ';
        memcpy(&buf[n], p, wl);
        n += wl;
        p = e;
    }
    if (n > 0) { buf[n] = '\0'; put_text_at(line, 0, buf); line++; }
    return line;
}

/* ---------- Pumps ---------- */
typedef struct {
    const char    *name;        // for the serial log
    const char    *msg;         // OLED text
    gpio_num_t     led;
    uint32_t       toggle_ms;   // blink: LED changes state every toggle_ms
    TaskHandle_t   handle;
    volatile bool  running;
} pump_t;

static pump_t pumps[3] = {
    { .name = "Task 1 (Pump A)", .msg = "Task 1: Red LED 1 Blinking: Rapid",     .led = PIN_LED1, .toggle_ms = 100  },
    { .name = "Task 2 (Pump B)", .msg = "Task 2: Green LED 2 Blinking: Slow",     .led = PIN_LED2, .toggle_ms = 1000 },
    { .name = "Task 3 (Pump C)", .msg = "Task 3: Yellow LED 3 Blinking: Medium",  .led = PIN_LED3, .toggle_ms = 400  },
};

static SemaphoreHandle_t   permits;                 // counting semaphore: free start-up permits
static volatile int64_t    refuse_until_us = 0;     // show "No Action Taken" until this time

static inline long long now_ms(void) { return esp_timer_get_time() / 1000; }

// Pump task: sleep until requested, take a permit WITHOUT waiting, run 5 s, give it back.
static void pump_task(void *pv) {
    pump_t *p = (pump_t *)pv;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);              // wait for a start request

        if (xSemaphoreTake(permits, 0) != pdTRUE) {           // no permit free: refuse
            refuse_until_us = esp_timer_get_time() + (int64_t)REFUSE_SHOW_MS * 1000;
            printf("[%6lld ms] %s: request refused, no permit free -> No Action Taken\n",
                   now_ms(), p->name);
            continue;                                         // nothing starts
        }

        p->running = true;                                    // OLED text appears via display_task
        printf("[%6lld ms] %s: permit taken (%u free) -> %s\n",
               now_ms(), p->name, (unsigned)uxSemaphoreGetCount(permits), p->msg);

        int64_t end = esp_timer_get_time() + (int64_t)PUMP_RUN_MS * 1000;
        bool on = false;
        while (1) {
            int64_t remaining_ms = (end - esp_timer_get_time()) / 1000;
            if (remaining_ms <= 0) break;
            on = !on;
            gpio_set_level(p->led, on);                       // blink at the pump's rate
            uint32_t d = p->toggle_ms;
            if ((int64_t)d > remaining_ms) d = (uint32_t)remaining_ms;
            delay_ms(d);
        }
        gpio_set_level(p->led, 0);                            // LED off

        p->running = false;
        xSemaphoreGive(permits);                              // give the permit back
        printf("[%6lld ms] %s: finished, permit returned (%u free)\n",
               now_ms(), p->name, (unsigned)uxSemaphoreGetCount(permits));

        ulTaskNotifyTake(pdTRUE, 0);                          // drop any stale request
    }
}

/* ---------- Switch task ---------- */
static inline bool sw1_pressed(void) { return gpio_get_level(PIN_SW1) == SW_PRESSED_LEVEL; }
static inline bool sw2_pressed(void) { return gpio_get_level(PIN_SW2) == SW_PRESSED_LEVEL; }

static void request_pump(int id) {
    if (pumps[id].running) {
        printf("[%6lld ms] %s already running, request ignored\n", now_ms(), pumps[id].name);
        return;
    }
    xTaskNotifyGive(pumps[id].handle);                        // ask the pump task to start
}

static void switch_task(void *pv) {
    while (1) {
        if (!sw1_pressed() && !sw2_pressed()) {               // idle: poll every 10 ms
            delay_ms(10);
            continue;
        }
        delay_ms(DEBOUNCE_MS);                                // 50 ms debounce window
        bool s1 = sw1_pressed();                              // read both switches together
        bool s2 = sw2_pressed();

        if (s1 && s2) {
            printf("[%6lld ms] Switch 1 + Switch 2 pressed -> request Pump C\n", now_ms());
            request_pump(2);
        } else if (s1) {
            printf("[%6lld ms] Switch 1 pressed -> request Pump A\n", now_ms());
            request_pump(0);
        } else if (s2) {
            printf("[%6lld ms] Switch 2 pressed -> request Pump B\n", now_ms());
            request_pump(1);
        }

        while (sw1_pressed() || sw2_pressed()) {              // wait until both released
            delay_ms(10);
        }
        delay_ms(DEBOUNCE_MS);
    }
}

#if DEBUG_SWITCH
// Prints the raw pin levels whenever they change. Released = idle level, pressed = other level.
static void debug_task(void *pv) {
    int l1 = -1, l2 = -1;
    while (1) {
        int a = gpio_get_level(PIN_SW1);
        int b = gpio_get_level(PIN_SW2);
        if (a != l1 || b != l2) {
            l1 = a; l2 = b;
            printf("[%6lld ms] raw levels: SW1 (GPIO%d) = %d, SW2 (GPIO%d) = %d\n",
                   now_ms(), (int)PIN_SW1, a, (int)PIN_SW2, b);
        }
        delay_ms(5);
    }
}
#endif

/* ---------- Display task ---------- */
static void display_task(void *pv) {
    int last_sig = -1;
    while (1) {
        bool refusing = esp_timer_get_time() < refuse_until_us;
        int sig = refusing ? 100
                           : ((pumps[0].running ? 1 : 0) | (pumps[1].running ? 2 : 0) | (pumps[2].running ? 4 : 0));
        if (sig != last_sig) {                                // redraw only on change
            last_sig = sig;
            memset(fb, 0, sizeof(fb));
            if (refusing) {
                put_text_at(1, (OLED_W - 15 * 6) / 2, "No Action Taken");
            } else if (sig == 0) {
                put_text_at(0, 0, "Pump Start-Up Panel");
                put_text_at(1, 0, "Sw1=A  Sw2=B  Both=C");
                put_text_at(2, 0, "Max 2 pumps at once");
            } else {
                int line = 0;
                for (int i = 0; i < 3; i++)
                    if (pumps[i].running) line = put_wrapped(line, pumps[i].msg);
            }
            oled_flush();
        }
        delay_ms(50);
    }
}

void app_main(void) {
    // LEDs: outputs, off
    gpio_config_t leds = {
        .pin_bit_mask = (1ULL << PIN_LED1) | (1ULL << PIN_LED2) | (1ULL << PIN_LED3),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&leds);
    for (int i = 0; i < 3; i++) gpio_set_level(pumps[i].led, 0);

    // Switches: inputs. Pull-up if pressed = low, pull-down if pressed = high.
    gpio_config_t sws = {
        .pin_bit_mask = (1ULL << PIN_SW1) | (1ULL << PIN_SW2),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = (SW_PRESSED_LEVEL == 0) ? GPIO_PULLUP_ENABLE   : GPIO_PULLUP_DISABLE,
        .pull_down_en = (SW_PRESSED_LEVEL == 0) ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&sws);

    // I2C + OLED
    i2c_master_bus_config_t bc = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = PIN_SDA,
        .scl_io_num        = PIN_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
    oled_init(bus);

    // Permit logic: counting semaphore, maximum 2, initial count 2
    permits = xSemaphoreCreateCounting(2, 2);
    printf("Pump panel ready: 2 start-up permits, tick rate %d Hz\n", (int)configTICK_RATE_HZ);

    xTaskCreate(pump_task, "Task 1", 4096, &pumps[0], PRIO_PUMP, &pumps[0].handle);
    xTaskCreate(pump_task, "Task 2", 4096, &pumps[1], PRIO_PUMP, &pumps[1].handle);
    xTaskCreate(pump_task, "Task 3", 4096, &pumps[2], PRIO_PUMP, &pumps[2].handle);
    xTaskCreate(display_task, "Display", 4096, NULL, PRIO_DISPLAY, NULL);
    xTaskCreate(switch_task,  "Switch",  4096, NULL, PRIO_SWITCH,  NULL);
#if DEBUG_SWITCH
    xTaskCreate(debug_task, "Debug", 3072, NULL, PRIO_DEBUG, NULL);
#endif
}