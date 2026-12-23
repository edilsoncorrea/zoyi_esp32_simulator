#include "bluetooth.hpp"
#include "framing.hpp"
#include "session.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <algorithm>

extern "C" void ble_store_config_init(void);

namespace bluetooth {
namespace {

constexpr char kTag[] = "bluetooth";
constexpr uint16_t kNone = BLE_HS_CONN_HANDLE_NONE;
std::string deviceName;
uint32_t passkey;
uint8_t addressType;
uint16_t txHandle;
StreamBufferHandle_t received;
std::atomic<uint16_t> connection{kNone};
std::atomic<bool> subscribed{false};

// 6E40000x-B5A3-F393-E0A9-E50E24DCCA9E, least significant byte first.
#define NUS_UUID(x) BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, x, 0x00, 0x40, 0x6E)
const ble_uuid128_t serviceUuid = NUS_UUID(0x01), rxUuid = NUS_UUID(0x02), txUuid = NUS_UUID(0x03);

int onAccess(uint16_t, uint16_t, ble_gatt_access_ctxt *context, void *) {
    if (context->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;
    uint8_t data[256];
    uint16_t size = 0;
    if (ble_hs_mbuf_to_flat(context->om, data, sizeof data, &size)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    // Never keeps half a command: what does not fit is refused whole.
    if (xStreamBufferSpacesAvailable(received) < size) return BLE_ATT_ERR_INSUFFICIENT_RES;
    xStreamBufferSend(received, data, size, 0);
    return 0;
}

const ble_gatt_chr_def characteristics[] = {
    {.uuid = &rxUuid.u, .access_cb = onAccess,
     .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN},
    {.uuid = &txUuid.u, .access_cb = onAccess,
     .flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC | BLE_GATT_CHR_F_NOTIFY_INDICATE_AUTHEN,
     .val_handle = &txHandle},
    {}};
const ble_gatt_svc_def services[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &serviceUuid.u, .characteristics = characteristics}, {}};

struct BleSink : sim::Sink {
    uint16_t link;
    explicit BleSink(uint16_t l) : link(l) {}
    bool write(const void *data, size_t size) override {
        const uint8_t *p = static_cast<const uint8_t *>(data);
        while (size) {
            const size_t part = std::min<size_t>(size, std::max(20, int(ble_att_mtu(link)) - 3));
            const uint64_t limit = session::clock.ms() + 5000;
            for (;;) {
                if (connection != link || !subscribed) return false;
                os_mbuf *packet = ble_hs_mbuf_from_flat(p, part);
                const int error = packet ? ble_gatts_notify_custom(link, txHandle, packet) : BLE_HS_ENOMEM;
                if (!error) break;
                if (error != BLE_HS_ENOMEM && error != BLE_HS_EBUSY) return false;
                if (session::clock.ms() > limit) { drop(); return false; } // the radio is stuck
                vTaskDelay(pdMS_TO_TICKS(3));
            }
            p += part;
            size -= part;
        }
        return true;
    }
    void drop() override { ble_gap_terminate(link, BLE_ERR_REM_USER_CONN_TERM); }
};

bool stillConnected(void *context) { return connection == *static_cast<uint16_t *>(context) && subscribed; }

void sessionTask(void *) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint16_t link = connection;
        if (link == kNone || !subscribed) continue;
        BleSink sink(link);
        if (!session::claim("Bluetooth")) { sink.drop(); continue; }
        session::clock.watch(stillConnected, &link);
        sim::LineReader lines;
        uint8_t buffer[256];
        bool open = true;
        while (open && stillConnected(&link)) {
            const size_t n = xStreamBufferReceive(received, buffer, sizeof buffer, pdMS_TO_TICKS(100));
            open = lines.feed(buffer, n, [&](const char *line) { return session::execute(line, sink); });
        }
        session::release();
    }
}
TaskHandle_t sessionHandle;

void advertise();

int onGap(ble_gap_event *event, void *) {
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
        if (event->connect.status) { advertise(); break; }
        // Packet length and PHY are left to the client: ble_gap_set_data_len() here hung the
        // controller, and the host reset after 12 s.
        // With a client that is already paired, encryption and its restored subscription can
        // come before this event: neither is cleared nor asked for again.
        connection = event->connect.conn_handle;
        ble_gap_conn_desc desc;
        if (!ble_gap_conn_find(connection, &desc) && !desc.sec_state.encrypted) ble_gap_security_initiate(connection);
        break;
    }
    case BLE_GAP_EVENT_DISCONNECT:
        connection = kNone;
        subscribed = false;
        xStreamBufferReset(received);
        advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE: advertise(); break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle != txHandle) break;
        if (event->subscribe.cur_notify) connection = event->subscribe.conn_handle;
        subscribed = event->subscribe.cur_notify;
        xTaskNotifyGive(sessionHandle);
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
            ble_sm_io io{};
            io.action = BLE_SM_IOACT_DISP;
            io.passkey = passkey;
            ESP_LOGI(kTag, "pairing: PIN %06lu", static_cast<unsigned long>(passkey));
            ble_sm_inject_io(event->passkey.conn_handle, &io);
        }
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING: { // the phone forgot us: the PIN is asked again
        ble_gap_conn_desc desc;
        if (!ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc)) ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    default: break;
    }
    return 0;
}

void advertise() {
    ble_hs_adv_fields fields{};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &serviceUuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    ble_hs_adv_fields answer{}; // the name goes here: both do not fit in one packet
    answer.name = reinterpret_cast<const uint8_t *>(deviceName.data());
    answer.name_len = uint8_t(deviceName.size());
    answer.name_is_complete = 1;
    ble_gap_adv_params params{};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    if (ble_gap_adv_set_fields(&fields) || ble_gap_adv_rsp_set_fields(&answer)
        || ble_gap_adv_start(addressType, nullptr, BLE_HS_FOREVER, &params, onGap, nullptr))
        ESP_LOGE(kTag, "advertising did not start");
}

void onSync() {
    ESP_ERROR_CHECK(ble_hs_util_ensure_addr(0) ? ESP_FAIL : ESP_OK);
    ESP_ERROR_CHECK(ble_hs_id_infer_auto(0, &addressType) ? ESP_FAIL : ESP_OK);
    ESP_LOGI(kTag, "%s, PIN %06lu", deviceName.c_str(), static_cast<unsigned long>(passkey));
    advertise();
}

void hostTask(void *) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

} // namespace

void start(const std::string &name, uint32_t pin) {
    deviceName = name;
    passkey = pin;
    received = xStreamBufferCreate(4096, 1);
    xTaskCreate(sessionTask, "ble_scpi", 8192, nullptr, 5, &sessionHandle);
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = onSync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(services) || ble_gatts_add_svcs(services)
                    || ble_svc_gap_device_name_set(deviceName.c_str()) ? ESP_FAIL : ESP_OK);
    ble_store_config_init();
    nimble_port_freertos_init(hostTask);
}

} // namespace bluetooth
