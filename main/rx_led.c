#include <stdbool.h>
#include <stdint.h>
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rx_led.h"

static TaskHandle_t led_task_handle;
static rmt_channel_handle_t led;
static rmt_encoder_handle_t encoder;

static esp_err_t show_blue(bool on)
{
    rmt_symbol_word_t symbols[25];
    uint32_t colour = on ? 0x000010 : 0; /* WS2812 GRB: blue. */
    for (unsigned i = 0; i < 24; ++i) {
        bool one = (colour & (1u << (23 - i))) != 0;
        symbols[i] = (rmt_symbol_word_t){
            .level0 = 1, .duration0 = one ? 8 : 4,
            .level1 = 0, .duration1 = one ? 4 : 8
        };
    }
    symbols[24] = (rmt_symbol_word_t){.duration0 = 1500, .duration1 = 1500};
    rmt_transmit_config_t config = {0};
    esp_err_t err = rmt_transmit(led, encoder, symbols, sizeof(symbols), &config);
    if (err != ESP_OK) return err;
    return rmt_tx_wait_all_done(led, -1);
}

static void led_task(void *argument)
{
    (void)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        (void)show_blue(true);
        vTaskDelay(pdMS_TO_TICKS(50));
        (void)show_blue(false);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void rx_led_init(void)
{
    rmt_tx_channel_config_t config = {
        .gpio_num = GPIO_NUM_48, .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000, .mem_block_symbols = 64,
        .trans_queue_depth = 1
    };
    rmt_copy_encoder_config_t copy = {};
    if (rmt_new_tx_channel(&config, &led) != ESP_OK) goto failed;
    if (rmt_new_copy_encoder(&copy, &encoder) != ESP_OK) goto failed;
    if (rmt_enable(led) != ESP_OK) goto failed;
    if (show_blue(false) != ESP_OK) {
        (void)rmt_disable(led);
        goto failed;
    }
    if (xTaskCreate(led_task, "blue_rx", 3072, NULL, 2, &led_task_handle) == pdPASS)
        return;
    (void)rmt_disable(led);
failed:
    if (encoder) (void)rmt_del_encoder(encoder);
    if (led) (void)rmt_del_channel(led);
    led_task_handle = NULL;
    ESP_LOGW("SWCAN_TEST", "Blue LED unavailable; CAN reception will continue");
}

void rx_led_blink(void)
{
    /* Visible activity flashes without delaying the receive task. */
    if (led_task_handle) xTaskNotifyGive(led_task_handle);
}
