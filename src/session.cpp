#include "session.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>

#if defined SIM_MODEL_ZT702S
#define SIM_PROFILE sim::kZt702s
#elif defined SIM_MODEL_ZT703S
#define SIM_PROFILE sim::kZt703s
#else
#error "Choose a model: SIM_MODEL_ZT702S or SIM_MODEL_ZT703S"
#endif

namespace session {

Clock clock;
static std::atomic_flag busy = ATOMIC_FLAG_INIT;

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

bool claim(const char *who) {
    if (busy.test_and_set()) {
        ESP_LOGW("session", "%s refused: another client is connected", who);
        return false;
    }
    ESP_LOGI("session", "%s connected", who);
    simulator().openSession();
    return true;
}

void release() {
    clock.watch(nullptr, nullptr);
    ESP_LOGI("session", "disconnected");
    busy.clear();
}

} // namespace session
