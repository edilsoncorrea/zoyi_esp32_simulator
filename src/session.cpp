#include "session.hpp"
#include "scpi_text.hpp"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include <algorithm>
#include <cstring>
#if __has_include("secrets.h")
#include "secrets.h"
#endif

#if defined SIM_MODEL_ZT702S
#define SIM_PROFILE sim::kZt702s
#elif defined SIM_MODEL_ZT703S
#define SIM_PROFILE sim::kZt703s
#else
#error "Choose a model: SIM_MODEL_ZT702S or SIM_MODEL_ZT703S"
#endif

// The C3 has one radio for both. With Bluetooth on, Wi-Fi in Station mode lost most of its
// packets, so only one of them runs.
#ifndef SIM_RADIO
#define SIM_RADIO Wifi
#endif

namespace session {

Clock clock;
static std::atomic_flag busy = ATOMIC_FLAG_INIT;
static std::atomic<unsigned> presses{0};
static bool keptExternal = false;

void nextSignal() { ++presses; }

void restoreGenerator() {
    nvs_handle_t store;
    uint8_t kept = 0;
    if (nvs_open("simulator", NVS_READONLY, &store) == ESP_OK) {
        nvs_get_u8(store, "external", &kept);
        nvs_close(store);
    }
    keptExternal = kept != 0;
    if (keptExternal) simulator().external(true);
}

static void applyPresses() {
    for (unsigned n = presses.exchange(0); n; --n) {
        simulator().nextSignal();
        ESP_LOGI("session", "signal: %s", simulator().signalName());
    }
}

static void keepGenerator() {
    const bool external = simulator().external();
    if (external == keptExternal) return;
    keptExternal = external;
    nvs_handle_t store;
    if (nvs_open("simulator", NVS_READWRITE, &store) != ESP_OK) return;
    if (nvs_set_u8(store, "external", external) != ESP_OK || nvs_commit(store) != ESP_OK)
        ESP_LOGW("session", "the generator choice was not kept");
    nvs_close(store);
}

uint64_t Clock::ms() { return uint64_t(esp_timer_get_time() / 1000); }

bool Clock::wait(uint32_t duration) {
    const uint64_t end = ms() + duration;
    for (;;) {
        if (connected_ && !connected_(context_)) return false;
        const uint64_t now = ms();
        if (now >= end) return true;
        vTaskDelay(pdMS_TO_TICKS(std::min<uint64_t>(end - now, 50)));
    }
}

sim::Simulator &simulator() {
    static sim::Simulator instance(SIM_PROFILE, clock, "0.1.0");
    return instance;
}

// The low byte is the radio, the rest marks the firmware: a new build starts with its own choice.
static uint32_t radioMark() {
    uint32_t mark;
    std::memcpy(&mark, esp_app_get_description()->app_elf_sha256, sizeof mark);
    return mark & 0xFFFFFF00u;
}

Radio radio() {
    nvs_handle_t store;
    uint32_t kept = 0;
    if (nvs_open("simulator", NVS_READONLY, &store) == ESP_OK) {
        const bool found = nvs_get_u32(store, "radio", &kept) == ESP_OK;
        nvs_close(store);
        if (found && (kept & 0xFFFFFF00u) == radioMark()) return Radio(kept & 1);
    }
    return Radio::SIM_RADIO;
}

bool execute(const char *line, sim::Sink &sink) {
    applyPresses();
    keepGenerator();
    std::string text(line);
    while (!text.empty() && (text.back() == '\r' || text.back() == ' ')) text.pop_back();
    const size_t space = text.find(' ');
    const std::string header = text.substr(0, space), value = space == std::string::npos ? "" : text.substr(space + 1);
    const bool query = !header.empty() && header.back() == '?';
    if (!sim::headerIs(header.substr(0, header.size() - query).c_str(), "SIM:RADio")) {
        const bool open = simulator().execute(line, sink);
        keepGenerator(); // SIM:GENerator
        return open;
    }
    const auto say = [&](const char *t) { return sink.write(t, std::strlen(t)); };
    if (query) return say(radio() == Radio::Wifi ? "WIFI\n" : "BLE\n");
    const bool ble = sim::headerIs(value.c_str(), "BLE");
    if (!ble && !sim::headerIs(value.c_str(), "WIFI")) return say("Use SIM:RADIO WIFI or SIM:RADIO BLE\n");
    nvs_handle_t store;
    ESP_ERROR_CHECK(nvs_open("simulator", NVS_READWRITE, &store));
    ESP_ERROR_CHECK(nvs_set_u32(store, "radio", radioMark() | uint32_t(ble)));
    ESP_ERROR_CHECK(nvs_commit(store));
    nvs_close(store);
    ESP_LOGI("session", "restarting with %s", ble ? "Bluetooth" : "Wi-Fi");
    sink.drop();
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

bool claim(const char *who) {
    if (busy.test_and_set()) {
        ESP_LOGW("session", "%s refused: another client is connected", who);
        return false;
    }
    ESP_LOGI("session", "%s connected", who);
    applyPresses();
    keepGenerator();
    simulator().openSession();
    return true;
}

void release() {
    clock.watch(nullptr, nullptr);
    ESP_LOGI("session", "disconnected");
    busy.clear();
}

} // namespace session
