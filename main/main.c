#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/twai.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_serial_output.h"
#include "hal/usb_serial_jtag_ll.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rx_led.h"

#define SWCAN_TX_GPIO GPIO_NUM_4
#define SWCAN_RX_GPIO GPIO_NUM_5
#define SWCAN_MODE0_GPIO GPIO_NUM_16

/* 29-bit GMLAN: prio bits 28-26, ParamID bits 25-13, reserved 12-8, source 7-0.
 * GMLAN_ID(4, 0x71, 0x80) == 0x100E2080. */
#define GMLAN_ID(prio, param, src)                                  \
    ((((uint32_t)(prio)) << 26) | (((uint32_t)(param)) << 13) |     \
     (((uint32_t)(src)) & 0xFFu))

/* Mirror of Truebyte_Climate_Project/controller/climate_database.py.
 * Captured live on the vehicle: buttons are sent by SRC 0x80. The whole
 * panel is one knob: change PANEL_SRC and presence, keepalive, buttons and
 * both dials all move with it. 0x80-0x8F is the Entertainment/Audio block
 * (Bible sheet "29Bit ECU IDs").
 * SRC is 0x80, not a free address: this car's facia WAS 0x80. The HVAC's
 * "no comms with info system" DTC is keyed to a source ID, so announcing a
 * different address can never clear it. 0x80 appears in no capture from this
 * car, so there is nothing to collide with. */
#define PANEL_SRC 0x80u
#define CLIMATE_CONTROL_BUTTONS_ID        GMLAN_ID(4, 0x71, PANEL_SRC)
#define LEFT_CLIMATE_CONTROL_TEMP_DIAL_ID GMLAN_ID(4, 0x72, PANEL_SRC)
#define RIGHT_CLIMATE_CONTROL_TEMP_DIAL_ID GMLAN_ID(4, 0x73, PANEL_SRC)
#define CLIMATE_CONTROL_GENERAL_STATUS_ID GMLAN_ID(4, 0x64, 0x99) /* from SRC 0x99 */
#define CLIMATE_CONTROL_EXTENDED_STATUS_ID GMLAN_ID(4, 0x75, 0x99) /* from SRC 0x99 */

#define HVAC_BTN_DLC 6u
#define HVAC_BTN_IDLE {0x00, 0x00, 0x0C, 0x00, 0x0C, 0x00}
#define HVAC_BTN_FAN_UP {0x00, 0x00, 0x0C, 0x00, 0x0E, 0x00}
#define HVAC_BTN_FAN_DOWN {0x00, 0x00, 0x0C, 0x00, 0x0D, 0x00}
#define HVAC_BTN_REAR_DEMIST {0x00, 0x00, 0x0C, 0x00, 0x1C, 0x00}
#define HVAC_BTN_AIRFLOW_UP {0x00, 0x00, 0x0E, 0x00, 0x0C, 0x00}
#define HVAC_BTN_AIRFLOW_DOWN {0x00, 0x00, 0x0D, 0x00, 0x0C, 0x00}
#define HVAC_BTN_ZONE {0x00, 0x00, 0x4C, 0x00, 0x0C, 0x00}
#define HVAC_BTN_AC {0x00, 0x80, 0x0C, 0x00, 0x0C, 0x00}
#define HVAC_BTN_AUTO {0x00, 0x01, 0x0C, 0x00, 0x0C, 0x00}
#define HVAC_BTN_RECIRC {0x00, 0x40, 0x0C, 0x00, 0x0C, 0x00}
#define HVAC_BTN_FRONT_DEMIST {0x00, 0x04, 0x0C, 0x00, 0x0C, 0x00}
#define HVAC_BTN_OFF {0x00, 0x00, 0x8C, 0x00, 0x0C, 0x00}

#define HVAC_DIAL_DLC 2u
#define HVAC_DIAL_IDLE {0x80, 0x00}
#define HVAC_DIAL_CW {0x80, 0x01}
#define HVAC_DIAL_CCW {0x80, 0xFF}

/* Node alive, exactly as the head unit broadcasts it: 0FFFE0<SRC>, DLC 0.
 * Mate's car: SRC 0x80 sends 0FFFE080 every ~2.4 s. Nodes on the same bus
 * that do it at 1.2 s, so 1.2 s is inside tolerance and keeps us clearly live. */
#define HVAC_NODE_ALIVE_ID  (0x0FFFE000u | PANEL_SRC) /* ParamID 0x7FFF, prio 0 */

/* ...and its second announcement. The real climate panel (SRC 0x80) also
 * sends ParamID 0x145, DLC 2, payload 00 00 every ~1.207 s (73 frames in
 * swcan_frames_20261122_001355.log). Presence alone is NOT enough: the HVAC
 * will not take button input from a panel that has not advertised itself as
 * a panel. The working MCP2515 hack sends this next to the presence frame,
 * and that is the difference between it working and this build not working. */
#define HVAC_PANEL_STATUS_ID (0x1028A000u | PANEL_SRC) /* ParamID 0x145 */
#define HVAC_PANEL_STATUS_DLC 2u
#define HVAC_PANEL_STATUS {0x00, 0x00}

#define HVAC_PRESENCE_MS    1200u

static const char *TAG = "SWCAN_TEST";
/* GMW3089-2004 Appendix E, Table E1 design example: 2.0 us time quantum,
 * 15 tq per 30 us bit, TSEG1+tQ = 26 us (86.67% sample point), TSEG2 = 4 us,
 * tSJW = 2 tq. At APB 80 MHz: 80 MHz / 160 = 500 kHz tq, x15 = 33.333 kbit/s. */
static const twai_timing_config_t SWCAN_33333_TIMING = {
    .brp = 160, .tseg_1 = 12, .tseg_2 = 2,
    .sjw = 2, .triple_sampling = false
};

static void transceiver_init(void)
{
    ESP_ERROR_CHECK(gpio_set_level(SWCAN_MODE0_GPIO, 1));
    gpio_config_t output = {
        .pin_bit_mask = 1ULL << SWCAN_MODE0_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&output));
    ESP_ERROR_CHECK(gpio_set_level(SWCAN_MODE0_GPIO, 1));

    /* S3 RX input; no separate bias GPIO. MODE1 is wired HIGH. */
    gpio_config_t rx = {
        .pin_bit_mask = 1ULL << SWCAN_RX_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&rx));
    vTaskDelay(pdMS_TO_TICKS(30));
}

static void can_init(void)
{
    twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(
        SWCAN_TX_GPIO, SWCAN_RX_GPIO, TWAI_MODE_NORMAL);
    general.tx_queue_len = 16;
    general.rx_queue_len = 32;
    general.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
                             TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS;
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&general, &SWCAN_33333_TIMING, &filter));
    ESP_ERROR_CHECK(twai_start());
}

static void receive_task(void *argument)
{
    (void)argument;
    char hex[26];
    while (true) {
        twai_message_t message;
        if (twai_receive(&message, portMAX_DELAY) != ESP_OK) continue;
        rx_led_blink();
        unsigned length = message.data_length_code;
        if (length > sizeof(message.data)) length = sizeof(message.data);
        if (message.rtr) length = 0;
        size_t used = 0;
        hex[0] = '\0';
        for (unsigned i = 0; i < length; ++i)
            used += (size_t)snprintf(hex + used, sizeof(hex) - used, " %02X",
                                     message.data[i]);
        /* One write per frame. Two log calls here saturated 115200 baud and
         * starved IDLE0 until the task watchdog fired. */
        ESP_LOGI(TAG, "RX %s %08" PRIX32 " DLC=%u%s%s",
                 message.extd ? "EXT" : "STD", message.identifier,
                 message.data_length_code, message.rtr ? " RTR" : "", hex);
    }
}

static esp_err_t send_frame(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    twai_message_t message = {0};
    message.extd = 1;
    /* Auto-retry. Single shot (ss = 1) DROPS the frame on arbitration loss, and
     * on this ~45% loaded bus that discarded ~45% of every press and of the
     * presence heartbeat. twai_transmit() still returned ESP_OK because it only
     * confirms the frame was queued, so the loss was invisible in the log and
     * only showed up as tx_failed_count == arb_lost_count. With ss = 0 the
     * controller waits for the bus and retries until it wins arbitration, which
     * is what the real panel does. */
    message.ss = 0;
    message.identifier = id;
    message.data_length_code = dlc;
    if (dlc) memcpy(message.data, data, dlc);
    return twai_transmit(&message, pdMS_TO_TICKS(50));
}

static void tx_presence(void)
{
    static const uint8_t panel[HVAC_PANEL_STATUS_DLC] = HVAC_PANEL_STATUS;
    esp_err_t e1 = send_frame(HVAC_NODE_ALIVE_ID, NULL, 0);
    esp_err_t e2 = send_frame(HVAC_PANEL_STATUS_ID, panel, HVAC_PANEL_STATUS_DLC);
    /* The return value used to be discarded, which made "are presence frames
     * actually on the wire?" unfalsifiable. Only log failures so this cannot
     * re-create the UART starvation that caused the earlier watchdog. */
    if (e1 != ESP_OK || e2 != ESP_OK)
        ESP_LOGW(TAG, "PRESENCE FAIL %08" PRIX32 " %s / %08" PRIX32 " %s",
                 HVAC_NODE_ALIVE_ID, esp_err_to_name(e1),
                 HVAC_PANEL_STATUS_ID, esp_err_to_name(e2));
}

static void hvac_buttons(const uint8_t payload[HVAC_BTN_DLC])
{
    esp_err_t err = send_frame(CLIMATE_CONTROL_BUTTONS_ID, payload, HVAC_BTN_DLC);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "TX %08" PRIX32 " failed: %s", CLIMATE_CONTROL_BUTTONS_ID,
                 esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "TX %08" PRIX32 " %02X %02X %02X %02X %02X %02X",
             CLIMATE_CONTROL_BUTTONS_ID, payload[0], payload[1], payload[2],
             payload[3], payload[4], payload[5]);
    /* ec=0/0 with bus=0 means no bit/stuff/form error: the frame was structurally
     * valid and something ACKed it. tx_failed_count is NOT a health signal on its
     * own - it tracks arbitration loss too, and with ss=1 it means the frame was
     * thrown away before it ever reached the wire. */
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK)
        ESP_LOGI(TAG, "TXSTAT ec=%lu/%lu failed=%lu arb=%lu bus=%lu",
                 (unsigned long)st.tx_error_counter,
                 (unsigned long)st.rx_error_counter,
                 (unsigned long)st.tx_failed_count,
                 (unsigned long)st.arb_lost_count,
                 (unsigned long)st.bus_error_count);
}

/* One tap = press frame, then the release frame, as the radio does it. */
static void hvac_tap(const uint8_t press[HVAC_BTN_DLC])
{
    static const uint8_t idle[HVAC_BTN_DLC] = HVAC_BTN_IDLE;
    hvac_buttons(press);
    vTaskDelay(pdMS_TO_TICKS(300));
    hvac_buttons(idle);
}

static void hvac_dial(uint32_t id, const uint8_t step[HVAC_DIAL_DLC])
{
    static const uint8_t idle[HVAC_DIAL_DLC] = HVAC_DIAL_IDLE;
    esp_err_t err = send_frame(id, step, HVAC_DIAL_DLC);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "TX %08" PRIX32 " failed: %s", id, esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "TX %08" PRIX32 " %02X %02X", id, step[0], step[1]);
    vTaskDelay(pdMS_TO_TICKS(200));
    (void)send_frame(id, idle, HVAC_DIAL_DLC);
}

/* Keep SRC 0x80 alive the way the real head unit does, so the HVAC does not
 * discard button frames from a source it has never heard announce itself. */
static void presence_task(void *argument)
{
    (void)argument;
    tx_presence();
    ESP_LOGI(TAG, "TX %08" PRIX32 " + %08" PRIX32 " (panel alive) every %ums",
             HVAC_NODE_ALIVE_ID, HVAC_PANEL_STATUS_ID, HVAC_PRESENCE_MS);
    uint32_t n = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(HVAC_PRESENCE_MS));
        tx_presence();
        /* ~10 s heartbeat. Presence is priority 0 - the highest on the bus - so
         * arbitration loss cannot be what stops it. A frozen arb= across two
         * lines means the frames really are going out. */
        if (++n % 8 == 0) {
            twai_status_info_t st;
            if (twai_get_status_info(&st) == ESP_OK)
                ESP_LOGI(TAG, "PRESENCE n=%lu id=%08" PRIX32 "/%08" PRIX32
                              " ec=%lu/%lu arb=%lu failed=%lu",
                         (unsigned long)n, HVAC_NODE_ALIVE_ID,
                         HVAC_PANEL_STATUS_ID,
                         (unsigned long)st.tx_error_counter,
                         (unsigned long)st.rx_error_counter,
                         (unsigned long)st.arb_lost_count,
                         (unsigned long)st.tx_failed_count);
        }
    }
}

#define KEY_BTN(ch, label, macro)                                    \
    case ch: {                                                       \
        static const uint8_t p[HVAC_BTN_DLC] = macro;                \
        ESP_LOGI(TAG, "KEY '%c' %s via %c", ch, label, src);         \
        hvac_tap(p);                                                 \
        break;                                                       \
    }

#define KEY_DIAL(ch, label, id, macro)                               \
    case ch: {                                                       \
        static const uint8_t p[HVAC_DIAL_DLC] = macro;               \
        ESP_LOGI(TAG, "KEY '%c' %s via %c", ch, label, src);         \
        hvac_dial(id, p);                                            \
        break;                                                       \
    }

/* This build installs no UART or USB-JTAG driver, so stdin is bolted to one
 * fixed port and idf_monitor happily types into the other. Poll both hardware
 * RX FIFOs and take the byte wherever it landed.
 *   'U' = native USB / USB-Serial-JTAG, 'S' = UART0 bridge. */
static int console_get_key(char *src)
{
    uint8_t c;
    if (usb_serial_jtag_ll_rxfifo_data_available() &&
        usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1) {
        *src = 'U';
        return c;
    }
    if (esp_rom_output_rx_one_char(&c) == 0) {
        *src = 'S';
        return c;
    }
    return -1;
}

static void console_task(void *argument)
{
    (void)argument;
    for (;;) {
        char src = '?';
        int key = console_get_key(&src);
        if (key < 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        switch (key) {
            KEY_BTN('u', "fan up", HVAC_BTN_FAN_UP)
            KEY_BTN('d', "fan down", HVAC_BTN_FAN_DOWN)
            KEY_BTN('a', "airflow up", HVAC_BTN_AIRFLOW_UP)
            KEY_BTN('s', "airflow down", HVAC_BTN_AIRFLOW_DOWN)
            KEY_BTN('c', "A/C", HVAC_BTN_AC)
            KEY_BTN('t', "auto", HVAC_BTN_AUTO)
            KEY_BTN('r', "recirculate", HVAC_BTN_RECIRC)
            KEY_BTN('e', "rear demist", HVAC_BTN_REAR_DEMIST)
            KEY_BTN('f', "front demist", HVAC_BTN_FRONT_DEMIST)
            KEY_BTN('z', "single/dual zone", HVAC_BTN_ZONE)
            KEY_BTN('o', "off", HVAC_BTN_OFF)
            KEY_DIAL('j', "left temp -", LEFT_CLIMATE_CONTROL_TEMP_DIAL_ID, HVAC_DIAL_CCW)
            KEY_DIAL('l', "left temp +", LEFT_CLIMATE_CONTROL_TEMP_DIAL_ID, HVAC_DIAL_CW)
            KEY_DIAL('n', "right temp -", RIGHT_CLIMATE_CONTROL_TEMP_DIAL_ID, HVAC_DIAL_CCW)
            KEY_DIAL('m', "right temp +", RIGHT_CLIMATE_CONTROL_TEMP_DIAL_ID, HVAC_DIAL_CW)
            case '?':
                ESP_LOGI(TAG, "keys: u/d fan, a/s airflow, c A/C, t auto, r recirc, "
                              "e rear demist, f front demist, z zone, o off, "
                              "j/l left temp -/+, n/m right temp -/+");
                break;
            default:
                if (key != '\r' && key != '\n')
                    ESP_LOGI(TAG, "unknown key 0x%02X via %c ('?' for help)", key, src);
                break;
        }
    }
}

void app_main(void)
{
    transceiver_init();
    rx_led_init();
    can_init();
    ESP_LOGI(TAG, "build %s %s", __DATE__, __TIME__);
    ESP_LOGI(TAG, "ESP32-S3 N8R2 SWCAN receiver ready");
    ESP_LOGI(TAG, "TX=4 RX=5 MODE0=16 HIGH RGB=48 blue bitrate=33.333k SJW=3");
    ESP_LOGI(TAG, "keys: u/d fan, a/s airflow, c A/C, t auto, r recirc, "
                  "e rear demist, f front demist, z zone, o off, "
                  "j/l left temp -/+, n/m right temp -/+");
    ESP_ERROR_CHECK(xTaskCreate(receive_task, "swcan_rx", 4096, NULL, 10, NULL)
                    == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(console_task, "swcan_key", 4096, NULL, 5, NULL)
                    == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(presence_task, "swcan_alive", 3072, NULL, 3, NULL)
                    == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
