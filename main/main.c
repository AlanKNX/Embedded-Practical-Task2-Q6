/**
 * @file main.c
 * @brief Question 4: Mutex and Binary Semaphore - Single-Lane Loading-Dock Gate Beacon
 *        Target: Seeed Studio XIAO ESP32-C3 (ESP-IDF v5.x, FreeRTOS)
 *        Pinout: SW1 -> GPIO3 (D1), SW2 -> GPIO4 (D2), LED1 -> GPIO5 (D3),
 *                OLED SDA -> GPIO8 (D8), OLED SCL -> GPIO9 (D9)
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"

/* =========================================================================
 * NAMED CONSTANTS & HARDWARE CONFIGURATION
 * ========================================================================= */
static const char *TAG = "DOCK_GATE";

/* GPIO Pin Mapping (Excludes GPIO6 & GPIO7; keeps active switches off strapping pins) */
#define SW1_ENTERING_GPIO           GPIO_NUM_3   /* XIAO D1: Switch 1 (Active-Low) */
#define SW2_LEAVING_GPIO            GPIO_NUM_4   /* XIAO D2: Switch 2 (Active-Low) */
#define BEACON_LED1_GPIO            GPIO_NUM_5   /* XIAO D3: Red LED1 + 330 ohm */
#define OLED_I2C_SDA_GPIO           GPIO_NUM_8   /* XIAO D8: Remapped I2C SDA */
#define OLED_I2C_SCL_GPIO           GPIO_NUM_9   /* XIAO D9: Remapped I2C SCL */

/* Logic Level Constants */
#define SWITCH_PRESSED_LEVEL        0
#define LED_ON_LEVEL                1
#define LED_OFF_LEVEL               0

/* Timing Constants (milliseconds) */
#define DEBOUNCE_DELAY_MS           50
#define GATE_CYCLE_DURATION_MS      5000
#define RAPID_BLINK_TOGGLE_MS       100
#define SLOW_BLINK_TOGGLE_MS        1000
#define REFUSED_DISPLAY_MS          600

/* I2C & SSD1306 OLED Constants */
#define I2C_PORT_NUM                I2C_NUM_0
#define I2C_CLOCK_SPEED_HZ          400000
#define I2C_XFER_TIMEOUT_MS         100
#define SSD1306_I2C_ADDRESS         0x3C
#define OLED_WIDTH_PX               128
#define OLED_HEIGHT_PX              32
#define OLED_MAX_CHARS_PER_LINE     21
#define OLED_STATUS_LINE_1          1
#define OLED_STATUS_LINE_2          2

/* FreeRTOS Task Parameters */
#define TASK_STACK_SIZE_BYTES       4096
#define GATE_TASK_PRIORITY          (tskIDLE_PRIORITY + 2)

/* Display Messages (Requirement R2) */
static const char *MSG_RAPID_BLINK  = "LED Blinking: Rapid";
static const char *MSG_SLOW_BLINK   = "LED Blinking: Slow";
static const char *MSG_NO_ACTION_L1 = "No Action Is";
static const char *MSG_NO_ACTION_L2 = "Performed";

/* =========================================================================
 * GLOBAL RTOS HANDLES & SHARED STATE
 * ========================================================================= */
static SemaphoreHandle_t xSw1Semaphore = NULL;
static SemaphoreHandle_t xSw2Semaphore = NULL;
static SemaphoreHandle_t xGateMutex    = NULL;
static SemaphoreHandle_t xOledMutex    = NULL;

static i2c_master_dev_handle_t xOledDevHandle = NULL;
static const char *pcActiveGateStatus = NULL; /* Tracks active cycle text for T3 */

/* 5x7 ASCII Font Table (0x20 ' ' to 0x7E '~') */
static const uint8_t FONT_5X7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00},
    {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00},
    {0x00,0x41,0x22,0x1C,0x00}, {0x08,0x2A,0x1C,0x2A,0x08}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00},
    {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00},
    {0x00,0x56,0x36,0x00,0x00}, {0x00,0x08,0x14,0x22,0x41}, {0x14,0x14,0x14,0x14,0x14},
    {0x41,0x22,0x14,0x08,0x00}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E},
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x01,0x01},
    {0x3E,0x41,0x41,0x51,0x32}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x04,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F}, {0x7F,0x20,0x18,0x20,0x7F}, {0x63,0x14,0x08,0x14,0x63},
    {0x03,0x04,0x78,0x04,0x03}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x00,0x7F,0x41,0x41},
    {0x02,0x04,0x08,0x10,0x20}, {0x41,0x41,0x7F,0x00,0x00}, {0x04,0x02,0x01,0x02,0x04},
    {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78},
    {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F},
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x08,0x14,0x54,0x54,0x3C},
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00},
    {0x00,0x7F,0x10,0x28,0x44}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78},
    {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08},
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C},
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C},
    {0x44,0x64,0x54,0x4C,0x44}
};

/* =========================================================================
 * SSD1306 OLED DRIVER (PROTECTED BY xOledMutex)
 * ========================================================================= */
static esp_err_t oled_send_cmd(uint8_t cmd)
{
    uint8_t pkt[2] = {0x00, cmd};
    return i2c_master_transmit(xOledDevHandle, pkt, sizeof(pkt), I2C_XFER_TIMEOUT_MS);
}

static void oled_clear(void)
{
    uint8_t zero_row[OLED_WIDTH_PX + 1];
    memset(zero_row, 0x00, sizeof(zero_row));
    zero_row[0] = 0x40;

    for (uint8_t page = 0; page < (OLED_HEIGHT_PX / 8); page++) {
        oled_send_cmd(0xB0 + page);
        oled_send_cmd(0x00);
        oled_send_cmd(0x10);
        i2c_master_transmit(xOledDevHandle, zero_row, sizeof(zero_row), I2C_XFER_TIMEOUT_MS);
    }
}

static esp_err_t oled_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_PORT_NUM,
        .scl_io_num = OLED_I2C_SCL_GPIO,
        .sda_io_num = OLED_I2C_SDA_GPIO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SSD1306_I2C_ADDRESS,
        .scl_speed_hz = I2C_CLOCK_SPEED_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &xOledDevHandle));

    const uint8_t multiplex = (OLED_HEIGHT_PX == 32) ? 0x1F : 0x3F;
    const uint8_t com_pins  = (OLED_HEIGHT_PX == 32) ? 0x02 : 0x12;

    const uint8_t init_cmds[] = {
        0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0xCF, 0xA1, 0xA6, 0xA8, multiplex, 0xA4, 0xD3,
        0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, com_pins, 0xDB,
        0x40, 0x8D, 0x14, 0xAF
    };
    for (size_t i = 0; i < sizeof(init_cmds); i++) {
        if (oled_send_cmd(init_cmds[i]) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    oled_clear();
    return ESP_OK;
}

static void oled_write_page(uint8_t page, const char *text)
{
    char padded[OLED_MAX_CHARS_PER_LINE];
    uint8_t pixel_buf[OLED_WIDTH_PX + 1];

    size_t len = strnlen(text, OLED_MAX_CHARS_PER_LINE);
    memset(padded, ' ', OLED_MAX_CHARS_PER_LINE);
    memcpy(padded, text, len);

    memset(pixel_buf, 0x00, sizeof(pixel_buf));
    pixel_buf[0] = 0x40;

    for (size_t i = 0; i < OLED_MAX_CHARS_PER_LINE; i++) {
        char c = padded[i];
        uint8_t idx = (c >= 0x20 && c <= 0x7E) ? (uint8_t)(c - 0x20) : 0;
        memcpy(&pixel_buf[1 + (i * 6)], FONT_5X7[idx], 5);
    }

    oled_send_cmd(0xB0 + page);
    oled_send_cmd(0x00);
    oled_send_cmd(0x10);
    i2c_master_transmit(xOledDevHandle, pixel_buf, sizeof(pixel_buf), I2C_XFER_TIMEOUT_MS);
}

/**
 * @brief Thread-safe helper to update the two-line OLED status message.
 */
static void oled_show_status(const char *line1, const char *line2)
{
    if (xSemaphoreTake(xOledMutex, portMAX_DELAY) == pdTRUE) {
        oled_write_page(OLED_STATUS_LINE_1, line1);
        oled_write_page(OLED_STATUS_LINE_2, line2);
        xSemaphoreGive(xOledMutex);
    }
}

/* =========================================================================
 * GPIO INTERRUPT SERVICE ROUTINES (SHORT, ...FromISR API ONLY)
 * ========================================================================= */
static void IRAM_ATTR sw1_isr_handler(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(xSw1Semaphore, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void IRAM_ATTR sw2_isr_handler(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(xSw2Semaphore, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* =========================================================================
 * SHARED GATE CONTROLLER ROUTINE (CALLED BY BOTH GATE TASKS)
 * ========================================================================= */
static void process_gate_request(const char *task_name,
                                 SemaphoreHandle_t xMySwitchSem,
                                 uint32_t toggle_period_ms,
                                 const char *active_oled_msg)
{
    /* 1. Software debounce delay (50 ms) */
    vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_DELAY_MS));

    /* Drain any extra bounce interrupt that occurred during the 50 ms window */
    xSemaphoreTake(xMySwitchSem, 0);

    /* 2. Sample steady-state levels of both active-low switches */
    bool sw1_pressed = (gpio_get_level(SW1_ENTERING_GPIO) == SWITCH_PRESSED_LEVEL);
    bool sw2_pressed = (gpio_get_level(SW2_LEAVING_GPIO)  == SWITCH_PRESSED_LEVEL);

    /* Requirement R1 & Test T2: If both buttons are pressed together, do nothing */
    if (sw1_pressed && sw2_pressed) {
        ESP_LOGW(TAG, "[%s] Both switches pressed simultaneously -> %s %s",
                 task_name, MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);
        if (pcActiveGateStatus == NULL) {
            oled_show_status(MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);
        }
        return;
    }

    /* Ignore spurious release noise if neither button is held after debounce */
    if (!sw1_pressed && !sw2_pressed) {
        return;
    }

    /* 3. Attempt non-blocking acquisition of the gate & LED1 mutex (timeout = 0) */
    if (xSemaphoreTake(xGateMutex, 0) == pdTRUE) {
        ESP_LOGI(TAG, "[%s] Gate granted -> %s (5 s cycle)", task_name, active_oled_msg);

        pcActiveGateStatus = active_oled_msg;
        oled_show_status(active_oled_msg, "");

        /* Blink LED1 for 5 seconds at the assigned toggle period */
        uint32_t elapsed_ms = 0;
        int led_state = LED_ON_LEVEL;
        gpio_set_level(BEACON_LED1_GPIO, led_state);

        while (elapsed_ms < GATE_CYCLE_DURATION_MS) {
            vTaskDelay(pdMS_TO_TICKS(toggle_period_ms));
            elapsed_ms += toggle_period_ms;
            if (elapsed_ms < GATE_CYCLE_DURATION_MS) {
                led_state = !led_state;
                gpio_set_level(BEACON_LED1_GPIO, led_state);
            }
        }

        /* End of 5 s cycle: turn beacon off, update OLED to idle, release mutex */
        gpio_set_level(BEACON_LED1_GPIO, LED_OFF_LEVEL);
        pcActiveGateStatus = NULL;
        oled_show_status(MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);

        ESP_LOGI(TAG, "[%s] 5 s cycle complete -> Gate released", task_name);
        xSemaphoreGive(xGateMutex);
    } else {
        /* Requirement R2 & Test T3: Gate busy -> refuse request & show briefly */
        ESP_LOGW(TAG, "[%s] Gate busy, request refused -> %s %s",
                 task_name, MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);

        oled_show_status(MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);
        vTaskDelay(pdMS_TO_TICKS(REFUSED_DISPLAY_MS));

        /* Restore active cycle's OLED text if the other task is still running */
        const char *ongoing = pcActiveGateStatus;
        if (ongoing != NULL) {
            oled_show_status(ongoing, "");
        }
    }
}

/* =========================================================================
 * FREERTOS TASKS
 * ========================================================================= */

/**
 * @brief Task 1: Waits for Switch 1 ("truck entering") and blinks rapidly (100 ms).
 */
static void vEnterGateTask(void *pvParameters)
{
    while (1) {
        if (xSemaphoreTake(xSw1Semaphore, portMAX_DELAY) == pdTRUE) {
            process_gate_request("Task 1 (Enter)",
                                 xSw1Semaphore,
                                 RAPID_BLINK_TOGGLE_MS,
                                 MSG_RAPID_BLINK);
        }
    }
}

/**
 * @brief Task 2: Waits for Switch 2 ("truck leaving") and blinks slowly (1000 ms).
 */
static void vLeaveGateTask(void *pvParameters)
{
    while (1) {
        if (xSemaphoreTake(xSw2Semaphore, portMAX_DELAY) == pdTRUE) {
            process_gate_request("Task 2 (Leave)",
                                 xSw2Semaphore,
                                 SLOW_BLINK_TOGGLE_MS,
                                 MSG_SLOW_BLINK);
        }
    }
}

/* =========================================================================
 * APPLICATION ENTRY POINT
 * ========================================================================= */
void app_main(void)
{
    /* Configure Red Beacon LED1 output (initially OFF) */
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << BEACON_LED1_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    gpio_set_level(BEACON_LED1_GPIO, LED_OFF_LEVEL);

    /* Configure SW1 and SW2 inputs with internal pull-ups & falling-edge ISRs */
    gpio_config_t sw_cfg = {
        .pin_bit_mask = (1ULL << SW1_ENTERING_GPIO) | (1ULL << SW2_LEAVING_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&sw_cfg));

    /* Create FreeRTOS binary semaphores and mutexes before enabling interrupts */
    xSw1Semaphore = xSemaphoreCreateBinary();
    xSw2Semaphore = xSemaphoreCreateBinary();
    xGateMutex    = xSemaphoreCreateMutex();
    xOledMutex    = xSemaphoreCreateMutex();
    configASSERT(xSw1Semaphore && xSw2Semaphore && xGateMutex && xOledMutex);

    /* Initialize OLED and display initial idle message */
    if (oled_init() == ESP_OK) {
        oled_show_status(MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);
    } else {
        ESP_LOGE(TAG, "SSD1306 OLED initialization failed; check wiring on GPIO8/GPIO9");
    }

    /* Install GPIO ISR service and attach handlers */
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(SW1_ENTERING_GPIO, sw1_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(SW2_LEAVING_GPIO,  sw2_isr_handler, NULL));

    /* Create gate control tasks */
    xTaskCreate(vEnterGateTask, "EnterGateTask", TASK_STACK_SIZE_BYTES,
                NULL, GATE_TASK_PRIORITY, NULL);
    xTaskCreate(vLeaveGateTask, "LeaveGateTask", TASK_STACK_SIZE_BYTES,
                NULL, GATE_TASK_PRIORITY, NULL);

    ESP_LOGI(TAG, "Loading-Dock Gate Beacon initialized (Idle: %s %s)",
             MSG_NO_ACTION_L1, MSG_NO_ACTION_L2);
}