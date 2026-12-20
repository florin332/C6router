#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "esp_zigbee_core.h"
#include "ha/esp_zigbee_ha_standard.h"

#define TAG "XIAO_C6_ROUTER"

// Pini hardware XIAO ESP32-C6
#define BUTTON_GPIO         GPIO_NUM_1   // D1 - Buton sonerie spre GND
#define STATUS_LED_GPIO     GPIO_NUM_15  // LED galben onboard (active LOW)
#define RF_SWITCH_ENABLE    GPIO_NUM_3   // Alimentare switch RF (0 = activ)
#define RF_SWITCH_SELECT    GPIO_NUM_14  // HIGH = Antena externa U.FL

#define HA_ENDPOINT         1
#define BUTTON_HOLD_RESET_MS 10000

static void init_hardware(void) {
    // Activeaza antena externa U.FL
    gpio_reset_pin(RF_SWITCH_ENABLE);
    gpio_set_direction(RF_SWITCH_ENABLE, GPIO_MODE_OUTPUT);
    gpio_set_level(RF_SWITCH_ENABLE, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    gpio_reset_pin(RF_SWITCH_SELECT);
    gpio_set_direction(RF_SWITCH_SELECT, GPIO_MODE_OUTPUT);
    gpio_set_level(RF_SWITCH_SELECT, 0); //  0 = Antena ceramica onboard, 1 = Antena externa U.FL

    // LED status
    gpio_reset_pin(STATUS_LED_GPIO);
    gpio_set_direction(STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(STATUS_LED_GPIO, 1); // Stins initial

    // Buton cu pull-up intern
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
}

static void send_toggle_to_coordinator(void) {
    esp_zb_zcl_on_off_cmd_t cmd_req;
    memset(&cmd_req, 0, sizeof(cmd_req));
    cmd_req.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000; // Coordonator SLZB-06p10U
    cmd_req.zcl_basic_cmd.dst_endpoint = 1;
    cmd_req.zcl_basic_cmd.src_endpoint = HA_ENDPOINT;
    cmd_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd_req.on_off_cmd_id = ESP_ZB_ZCL_CMD_ON_OFF_TOGGLE_ID;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_on_off_cmd_req(&cmd_req);
    esp_zb_lock_release();

    ESP_LOGI(TAG, "Comanda Toggle (0x0006) trimisa catre Coordonator!");
}

static void button_task(void *pvParameters) {
    uint32_t press_ms = 0;
    bool sent = false;

    while (1) {
        if (gpio_get_level(BUTTON_GPIO) == 0) {
            if (!sent) {
                sent = true;
                if (esp_zb_bdb_dev_joined()) {
                    send_toggle_to_coordinator();
                } else {
                    ESP_LOGW(TAG, "Neconectat inca la reteaua Zigbee!");
                }
            }
            press_ms += 50;
            if (press_ms >= BUTTON_HOLD_RESET_MS) {
                ESP_LOGW(TAG, "Factory reset Zigbee...");
                esp_zb_factory_reset();
            }
        } else {
            press_ms = 0;
            sent = false;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask) {
    ESP_ERROR_CHECK(esp_zb_bdb_start_top_level_commissioning(mode_mask));
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct) {
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initializare stiva Zigbee...");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Pornit ca ROUTER. Cautare retea...");
            if (esp_zb_bdb_is_factory_new()) {
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else {
                gpio_set_level(STATUS_LED_GPIO, 0); // Aprins continuu
            }
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Conectat cu succes la SLZB-06p10U!");
            gpio_set_level(STATUS_LED_GPIO, 0); // Aprins continuu
        } else {
            ESP_LOGI(TAG, "Retea negasita, reincerc in 1s...");
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
        break;
    default:
        break;
    }
}

static void zigbee_task(void *pvParameters) {
    esp_zb_cfg_t zb_nwk_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = {
            .max_children = 16,
        },
    };
    esp_zb_init(&zb_nwk_cfg);

    // Putere maxima TX (+20 dBm)
    esp_zb_set_tx_power(20);

    // Endpoint simplu On/Off Switch
    esp_zb_on_off_switch_cfg_t switch_cfg = ESP_ZB_DEFAULT_ON_OFF_SWITCH_CONFIG();
    esp_zb_ep_list_t *ep_list = esp_zb_on_off_switch_ep_create(HA_ENDPOINT, &switch_cfg);
    esp_zb_device_register(ep_list);

    esp_zb_set_primary_network_channel_set(ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_main_loop_iteration();
}

void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    init_hardware();

    esp_zb_platform_config_t config = {
        .radio_config = { .radio_mode = ZB_RADIO_MODE_NATIVE },
        .host_config = { .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE },
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));

    xTaskCreate(zigbee_task, "zigbee_main", 4096, NULL, 5, NULL);
    xTaskCreate(button_task, "button_task", 2048, NULL, 4, NULL);
}
