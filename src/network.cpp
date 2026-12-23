#include "network.hpp"
#include "framing.hpp"
#include "session.hpp"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mbedtls/base64.h"
#include "mbedtls/sha1.h"
#include <cstring>
#include <strings.h>
#if __has_include("secrets.h")
#include "secrets.h"
#endif

namespace network {
namespace {

constexpr char kTag[] = "network";
constexpr EventBits_t kConnected = 1, kFailed = 2;
EventGroupHandle_t events;
bool joined = false;

// ---- One client ------------------------------------------------------------

bool sendAll(int fd, const void *data, size_t size) {
    const char *p = static_cast<const char *>(data);
    while (size) {
        const int n = send(fd, p, size, 0);
        if (n <= 0) return false; // SO_SNDTIMEO covers a client that stopped reading
        p += n;
        size -= n;
    }
    return true;
}

struct SocketSink : sim::Sink {
    int fd;
    bool webSocket;
    SocketSink(int f, bool ws) : fd(f), webSocket(ws) {}
    bool frame(uint8_t opcode, const void *data, size_t size) {
        uint8_t header[10];
        const size_t n = sim::webSocketHeader(opcode, size, header);
        return sendAll(fd, header, n) && (!size || sendAll(fd, data, size));
    }
    bool write(const void *data, size_t size) override {
        return webSocket ? frame(2, data, size) : sendAll(fd, data, size);
    }
    void drop() override { shutdown(fd, SHUT_RDWR); }
};

bool stillConnected(void *context) {
    char byte;
    const int n = recv(*static_cast<int *>(context), &byte, 1, MSG_PEEK | MSG_DONTWAIT);
    return n > 0 || (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK));
}

std::string field(const std::string &request, const char *name) {
    const size_t size = std::strlen(name);
    for (size_t at = request.find("\r\n"); at != std::string::npos; at = request.find("\r\n", at)) {
        at += 2;
        if (strncasecmp(request.c_str() + at, name, size) || request[at + size] != ':') continue;
        size_t from = at + size + 1;
        while (request[from] == ' ') ++from;
        return request.substr(from, request.find("\r\n", from) - from);
    }
    return {};
}

bool refuse(int fd, const char *status) {
    const std::string text = std::string("HTTP/1.1 ") + status + "\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    sendAll(fd, text.data(), text.size());
    return false;
}

// Reads the request byte by byte: nothing after the header may be consumed.
bool readRequest(int fd, std::string &request) {
    char byte;
    while (request.size() < 2048) {
        if (recv(fd, &byte, 1, 0) != 1) return false;
        request += byte;
        if (request.size() >= 4 && !request.compare(request.size() - 4, 4, "\r\n\r\n")) return true;
    }
    return false;
}

bool acceptWebSocket(int fd, const std::string &request) {
    std::string key = field(request, "Sec-WebSocket-Key") + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    unsigned char digest[20], text[32];
    size_t length = 0;
    if (mbedtls_sha1(reinterpret_cast<const unsigned char *>(key.data()), key.size(), digest)
        || mbedtls_base64_encode(text, sizeof text, &length, digest, sizeof digest)) return false;
    const std::string answer = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                               "Sec-WebSocket-Accept: " + std::string(reinterpret_cast<char *>(text), length) + "\r\n\r\n";
    return sendAll(fd, answer.data(), answer.size());
}

// In Station mode the radio sleeps between beacons, which adds about 100 ms to each
// reply. It stays awake while a client is connected.
void keepAwake(bool on) {
    if (!joined) return;
    const esp_err_t error = esp_wifi_set_ps(on ? WIFI_PS_NONE : WIFI_PS_MIN_MODEM);
    if (error != ESP_OK) ESP_LOGW(kTag, "power save not changed: %s", esp_err_to_name(error));
}

void serve(int fd, bool webSocket) {
    SocketSink sink(fd, webSocket);
    sim::LineReader lines;
    sim::WebSocketReader frames;
    const timeval none{0, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &none, sizeof none); // an idle client may stay
    session::clock.watch(stillConnected, &fd);
    const auto run = [&](const char *line) { return session::execute(line, sink); };
    uint8_t buffer[512];
    for (bool open = true; open;) {
        const int n = recv(fd, buffer, sizeof buffer, 0);
        if (n <= 0) break;
        if (!webSocket) { open = lines.feed(buffer, n, run); continue; }
        for (int i = 0; i < n && open; ++i) {
            const std::string &data = frames.payload();
            switch (frames.feed(buffer[i])) {
            case sim::WebSocketReader::Event::None: break;
            case sim::WebSocketReader::Event::Data:
                open = lines.feed(reinterpret_cast<const uint8_t *>(data.data()), data.size(), run);
                break;
            case sim::WebSocketReader::Event::Ping: open = data.size() < 126 && sink.frame(10, data.data(), data.size()); break;
            case sim::WebSocketReader::Event::Close: sink.frame(8, nullptr, 0); open = false; break;
            case sim::WebSocketReader::Event::Error: open = false; break;
            }
        }
    }
}

struct Client { int fd; bool webSocket; };

void clientTask(void *argument) {
    const Client client = *static_cast<Client *>(argument);
    delete static_cast<Client *>(argument);
    const int fd = client.fd, on = 1, idle = 5, interval = 3, count = 3;
    const timeval limit{5, 0};
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof on); // a phone that left the network
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof interval);
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof count);
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &limit, sizeof limit);
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof limit);

    bool good = true;
    std::string request;
    if (client.webSocket) {
        good = readRequest(fd, request);
        if (good && (request.compare(0, 10, "GET /scpi ") || strcasecmp(field(request, "Upgrade").c_str(), "websocket")
                     || field(request, "Sec-WebSocket-Key").empty())) good = refuse(fd, "404 Not Found");
        // A page of another site must not drive the instrument; native clients send no Origin.
        if (good && !field(request, "Origin").empty()) good = refuse(fd, "403 Forbidden");
    }
    if (good && !session::claim(client.webSocket ? "WebSocket" : "TCP")) {
        if (client.webSocket) refuse(fd, "409 Conflict");
    } else if (good) {
        keepAwake(true);
        if (!client.webSocket || acceptWebSocket(fd, request)) serve(fd, client.webSocket);
        keepAwake(false);
        session::release();
    }
    shutdown(fd, SHUT_RDWR);
    close(fd);
    vTaskDelete(nullptr);
}

void listenTask(void *argument) {
    const bool webSocket = argument != nullptr;
    const int server = socket(AF_INET, SOCK_STREAM, IPPROTO_IP), on = 1;
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(webSocket ? 5026 : 5025);
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
    ESP_ERROR_CHECK(server >= 0 && !bind(server, reinterpret_cast<sockaddr *>(&address), sizeof address)
                    && !listen(server, 2) ? ESP_OK : ESP_FAIL);
    for (;;) {
        const int fd = accept(server, nullptr, nullptr);
        if (fd < 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        auto *client = new Client{fd, webSocket};
        if (xTaskCreate(clientTask, "client", 8192, client, 5, nullptr) != pdPASS) { delete client; close(fd); }
    }
}

// ---- Wi-Fi -----------------------------------------------------------------

void onEvent(void *, esp_event_base_t base, int32_t id, void *data) {
    static int attempts = 0;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) esp_wifi_connect();
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (joined || ++attempts < 5) esp_wifi_connect(); // once joined, keep trying for good
        else xEventGroupSetBits(events, kFailed);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        joined = true;
        const auto *got = static_cast<ip_event_got_ip_t *>(data);
        ESP_LOGI(kTag, "address " IPSTR ": tcp 5025, ws://" IPSTR ":5026/scpi", IP2STR(&got->ip_info.ip), IP2STR(&got->ip_info.ip));
        xEventGroupSetBits(events, kConnected);
    }
}

bool join([[maybe_unused]] const std::string &name) {
#ifdef SIM_WIFI_SSID
    wifi_config_t config{};
    std::strncpy(reinterpret_cast<char *>(config.sta.ssid), SIM_WIFI_SSID, sizeof config.sta.ssid);
    std::strncpy(reinterpret_cast<char *>(config.sta.password), SIM_WIFI_PASSWORD, sizeof config.sta.password);
    esp_netif_set_hostname(esp_netif_create_default_wifi_sta(), name.c_str());
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    const EventBits_t bits = xEventGroupWaitBits(events, kConnected | kFailed, pdFALSE, pdFALSE, pdMS_TO_TICKS(20000));
    if (bits & kConnected) return true;
    ESP_LOGW(kTag, "could not join the network of secrets.h");
    esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, onEvent);
    esp_wifi_stop();
#endif
    return false;
}

void openAccessPoint(const std::string &name, const std::string &password) {
    esp_netif_create_default_wifi_ap();
    wifi_config_t config{};
    config.ap.ssid_len = uint8_t(name.copy(reinterpret_cast<char *>(config.ap.ssid), sizeof config.ap.ssid));
    password.copy(reinterpret_cast<char *>(config.ap.password), sizeof config.ap.password - 1);
    config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    config.ap.max_connection = 2;
    config.ap.channel = 6;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(kTag, "access point %s, password %s: tcp 5025, ws://192.168.4.1:5026/scpi", name.c_str(), password.c_str());
}

} // namespace

void start(const std::string &name, const std::string &password) {
    events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, onEvent, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, onEvent, nullptr));
    if (!join(name)) openAccessPoint(name, password);
    xTaskCreate(listenTask, "tcp", 3072, nullptr, 4, nullptr);
    xTaskCreate(listenTask, "websocket", 3072, reinterpret_cast<void *>(1), 4, nullptr);
}

} // namespace network
