#include "bluetooth.hpp"
#include "network.hpp"
#include "session.hpp"
#include "bootloader_random.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include <cstdio>

// The PIN and the access point password are drawn once per board, kept in its
// flash and shown on the USB console: none is written in the source.
static uint32_t secret(nvs_handle_t store, const char *key, uint32_t limit) {
    uint32_t value = 0;
    if (nvs_get_u32(store, key, &value) == ESP_OK) return value;
    value = esp_random() % limit;
    ESP_ERROR_CHECK(nvs_set_u32(store, key, value));
    ESP_ERROR_CHECK(nvs_commit(store));
    return value;
}

// The BOOT button of the ESP32-C3 boards joins GPIO9 to ground. After the start it is an
// ordinary input, and another button can be wired to the same pin.
static void buttonTask(void *) {
    constexpr gpio_num_t kBoot = GPIO_NUM_9;
    gpio_reset_pin(kBoot); // input with pull-up
    gpio_set_direction(kBoot, GPIO_MODE_INPUT);
    gpio_set_pull_mode(kBoot, GPIO_PULLUP_ONLY);
    unsigned held = 0;
    for (;;) {
        held = gpio_get_level(kBoot) ? 0 : held + 1;
        if (held == 3) session::nextSignal(); // 60 ms, once per press
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

extern "C" void app_main() {
    esp_err_t state = nvs_flash_init();
    if (state == ESP_ERR_NVS_NO_FREE_PAGES || state == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        state = nvs_flash_init();
    }
    ESP_ERROR_CHECK(state);
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    char name[32], password[16];
    std::snprintf(name, sizeof name, "OpenOSC-SIM-%02X%02X", mac[4], mac[5]);

    session::restoreGenerator();
    nvs_handle_t store;
    ESP_ERROR_CHECK(nvs_open("simulator", NVS_READWRITE, &store));
    bootloader_random_enable(); // esp_random() needs an entropy source while the radio is off
    const uint32_t pin = secret(store, "pin", 1000000);
    std::snprintf(password, sizeof password, "sim-%08lu", static_cast<unsigned long>(secret(store, "wifi", 100000000)));
    bootloader_random_disable();
    nvs_close(store);
    if (session::radio() == session::Radio::Wifi) network::start(name, password);
    else bluetooth::start(name, pin);
    xTaskCreate(buttonTask, "button", 3072, nullptr, 2, nullptr);
    ESP_LOGI("main", "free memory: %lu bytes, lowest so far %lu", static_cast<unsigned long>(esp_get_free_heap_size()),
             static_cast<unsigned long>(esp_get_minimum_free_heap_size()));
}
