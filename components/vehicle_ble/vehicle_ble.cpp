// BLE link to the car, using NimBLE, that runs the tesla-ble library's Vehicle.
//
// Threading: NimBLE callbacks run in the NimBLE host task and only post events to a
// queue. The Vehicle object and the outgoing chunk queue are only used in vehicle_task.
// Each subscribed link gets a new id, so events and writes from an old link are ignored.

#include "vehicle_ble.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs.h"

#include "state_text.h"
#include "vehicle.h"
#include "vin_utils.h"

namespace {

const char *const TAG = "VEHICLE_BLE";

// Tesla's GATT service and characteristics, 00000211/212/213-b2d1-43f0-9b88-960cebf8b91e (little-endian)
const ble_uuid128_t SERVICE_UUID =
    BLE_UUID128_INIT(0x1e, 0xb9, 0xf8, 0xeb, 0x0c, 0x96, 0x88, 0x9b, 0xf0, 0x43, 0xd1, 0xb2, 0x11, 0x02, 0x00, 0x00);
const ble_uuid128_t WRITE_UUID = // messages to the car
    BLE_UUID128_INIT(0x1e, 0xb9, 0xf8, 0xeb, 0x0c, 0x96, 0x88, 0x9b, 0xf0, 0x43, 0xd1, 0xb2, 0x12, 0x02, 0x00, 0x00);
const ble_uuid128_t READ_UUID = // messages from the car
    BLE_UUID128_INIT(0x1e, 0xb9, 0xf8, 0xeb, 0x0c, 0x96, 0x88, 0x9b, 0xf0, 0x43, 0xd1, 0xb2, 0x13, 0x02, 0x00, 0x00);
const ble_uuid16_t CCCD_UUID = BLE_UUID16_INIT(BLE_GATT_DSC_CLT_CFG_UUID16);

constexpr const char *NVS_NAMESPACE = "tesla_ble";
constexpr const char *PRIVATE_KEY = "private_key"; // the library's storage name for the car key
constexpr uint32_t VEHICLE_TASK_STACK = 16384;     // the library keeps protobuf messages on the stack
constexpr UBaseType_t VEHICLE_TASK_PRIORITY = 5;
constexpr TickType_t LOOP_PERIOD = pdMS_TO_TICKS(20);
constexpr TickType_t COMMAND_POST_TIMEOUT = pdMS_TO_TICKS(100);
constexpr TickType_t PAIRING_RETRY_DELAY = pdMS_TO_TICKS(60000);
constexpr int MAX_PAIRING_ATTEMPTS = 3; // per boot, so an unattended car isn't prompted all night
constexpr int CONNECT_TIMEOUT_MS = 30000;
constexpr uint32_t SCAN_RETRY_MS = 1000;
constexpr UBaseType_t EVENT_QUEUE_LENGTH = 64;
constexpr int32_t MIN_TEMP_TENTHS = 150; // the car's cabin temperature range, 15.0 to 28.0 C
constexpr int32_t MAX_TEMP_TENTHS = 280;
constexpr int32_t MAX_SEAT_HEAT_LEVEL = 3;

// Lock and sleep state come from a security (VCSEC) poll, as in ESPHome's tesla-ble. The
// security controller answers over BLE while the rest of the car sleeps, so this never
// wakes it. Nothing else is read over BLE on a timer: charge and climate data come from
// CAN, which is passive, so this device can't keep the car awake by asking for data.
constexpr uint32_t VCSEC_POLL_MS = 10000;

enum class EventType : uint8_t {
    CONNECTED,
    DISCONNECTED,
    RX,
    TX_DONE,
    COMMAND
};

struct Event {
    EventType type;
    int status;                                   // TX_DONE: NimBLE status, 0 = OK
    uint32_t link_id;                             // CONNECTED, TX_DONE: the link the event belongs to
    std::vector<uint8_t> *data;                   // RX: owned by whoever takes the event off the queue
    vehicle_ble_cmd_t cmd = VEHICLE_BLE_CMD_LOCK; // COMMAND: what to send
    int32_t value = 0;                            // COMMAND: the command's value, already checked
};

// Log name for a command, or nullptr if the command is unknown
const char *command_name(vehicle_ble_cmd_t cmd) {
    switch (cmd) {
        case VEHICLE_BLE_CMD_LOCK:
            return "Lock";
        case VEHICLE_BLE_CMD_UNLOCK:
            return "Unlock";
        case VEHICLE_BLE_CMD_OPEN_TRUNK:
            return "Open boot";
        case VEHICLE_BLE_CMD_OPEN_FRUNK:
            return "Open frunk";
        case VEHICLE_BLE_CMD_OPEN_CHARGE_PORT:
            return "Open charge port";
        case VEHICLE_BLE_CMD_CLOSE_CHARGE_PORT:
            return "Close charge port";
        case VEHICLE_BLE_CMD_VENT_WINDOWS:
            return "Vent windows";
        case VEHICLE_BLE_CMD_CLOSE_WINDOWS:
            return "Close windows";
        case VEHICLE_BLE_CMD_CLIMATE:
            return "Climate";
        case VEHICLE_BLE_CMD_CLIMATE_TEMP:
            return "Set temperature";
        case VEHICLE_BLE_CMD_DEFROST:
            return "Defrost";
        case VEHICLE_BLE_CMD_STEERING_WHEEL_HEAT:
            return "Steering wheel heater";
        case VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT:
            return "Front left seat heater";
        case VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT:
            return "Front right seat heater";
        case VEHICLE_BLE_CMD_MEDIA_PLAY_PAUSE:
            return "Play/pause";
        case VEHICLE_BLE_CMD_MEDIA_NEXT:
            return "Next track";
        case VEHICLE_BLE_CMD_MEDIA_PREVIOUS:
            return "Previous track";
        case VEHICLE_BLE_CMD_VOLUME_UP:
            return "Volume up";
        case VEHICLE_BLE_CMD_VOLUME_DOWN:
            return "Volume down";
    }
    return nullptr;
}

bool command_value_ok(vehicle_ble_cmd_t cmd, int32_t value) {
    switch (cmd) {
        case VEHICLE_BLE_CMD_CLIMATE:
        case VEHICLE_BLE_CMD_DEFROST:
        case VEHICLE_BLE_CMD_STEERING_WHEEL_HEAT:
            return value == 0 || value == 1;
        case VEHICLE_BLE_CMD_CLIMATE_TEMP:
            return value >= MIN_TEMP_TENTHS && value <= MAX_TEMP_TENTHS;
        case VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT:
        case VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT:
            return value >= 0 && value <= MAX_SEAT_HEAT_LEVEL;
        default:
            return true;
    }
}

QueueHandle_t g_events = nullptr;
std::string g_vin;
std::string g_adv_name;                // the car's usual name, "S" + hex(SHA1(VIN)[:8]) + "C"; only used in logs
std::atomic<bool> g_connected{false};  // the vehicle task has handled CONNECTED
std::atomic<bool> g_link_ready{false}; // host side: subscribed on the current link, handles are valid
std::atomic<uint32_t> g_link_id{0};    // host side: id of the current subscribed link
std::atomic<uint16_t> g_conn_handle{BLE_HS_CONN_HANDLE_NONE};
std::atomic<uint16_t> g_write_handle{0};
ble_npl_callout g_scan_retry;
bool g_scan_retry_ready = false;
std::atomic<vehicle_ble_state_cb_t> g_state_cb{nullptr};

// Milliseconds since boot. Wraps after about 49 days; the unsigned differences used with it stay correct.
uint32_t now_ms() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

// Discovery state, only used in the NimBLE host task
bool g_addr_ready = false;
uint8_t g_own_addr_type = 0;
uint16_t g_svc_start = 0;
uint16_t g_svc_end = 0;
uint16_t g_read_handle = 0;
uint16_t g_read_end = 0;
uint8_t g_read_props = 0;
uint16_t g_cccd_handle = 0;

// Incoming data may be dropped if the queue is full (the library resyncs on the length
// prefix), but connection and write events must not be, so those wait for space.
bool post_event(const Event &event, TickType_t wait) {
    if (xQueueSend(g_events, &event, wait) != pdTRUE) {
        ESP_LOGW(TAG, "Event queue full, dropping event %d", static_cast<int>(event.type));
        delete event.data;
        return false;
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* NimBLE side (runs in the NimBLE host task)                                 */
/* -------------------------------------------------------------------------- */
void start_scan();
int gap_event(ble_gap_event *event, void *arg);

void reset_gatt_state() {
    g_write_handle = 0;
    g_svc_start = 0;
    g_svc_end = 0;
    g_read_handle = 0;
    g_read_end = 0;
    g_read_props = 0;
    g_cccd_handle = 0;
}

void fail_connection(const char *what, int status) {
    if (status == BLE_HS_ENOTCONN) {
        return; // the link has already gone; DISCONNECT handles it
    }
    ESP_LOGE(TAG, "%s failed: %d", what, status);
    ble_gap_terminate(g_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
}

int on_subscribed(uint16_t conn_handle, const ble_gatt_error *error, ble_gatt_attr *attr, void *arg) {
    if (error->status != 0) {
        fail_connection("Subscribing to the car's messages", error->status);
        return 0;
    }
    ESP_LOGI(TAG, "Connected to the car");
    const uint32_t link_id = g_link_id + 1;
    g_link_id = link_id;
    g_link_ready = true;
    post_event({EventType::CONNECTED, 0, link_id, nullptr}, portMAX_DELAY);
    return 0;
}

int on_descriptor(uint16_t conn_handle, const ble_gatt_error *error, uint16_t chr_val_handle, const ble_gatt_dsc *dsc,
                  void *arg) {
    if (error->status == 0) {
        if (g_cccd_handle == 0 && ble_uuid_cmp(&dsc->uuid.u, &CCCD_UUID.u) == 0) {
            g_cccd_handle = dsc->handle;
        }
        return 0;
    }
    if (error->status != BLE_HS_EDONE) {
        fail_connection("Descriptor discovery", error->status);
        return 0;
    }
    if (g_cccd_handle == 0) {
        fail_connection("Finding the read characteristic's CCCD", BLE_HS_ENOENT);
        return 0;
    }

    // Ask for notifications, or indications if that's all the characteristic offers
    const uint8_t value[2] = {static_cast<uint8_t>((g_read_props & BLE_GATT_CHR_PROP_NOTIFY) ? 0x01 : 0x02), 0x00};
    int rc = ble_gattc_write_flat(conn_handle, g_cccd_handle, value, sizeof(value), on_subscribed, nullptr);
    if (rc != 0) {
        fail_connection("Writing the CCCD", rc);
    }
    return 0;
}

int on_characteristic(uint16_t conn_handle, const ble_gatt_error *error, const ble_gatt_chr *chr, void *arg) {
    if (error->status == 0) {
        // The read characteristic's descriptors end just before the next characteristic
        if (g_read_handle != 0 && g_read_end == 0) {
            g_read_end = chr->def_handle - 1;
        }
        if (ble_uuid_cmp(&chr->uuid.u, &WRITE_UUID.u) == 0) {
            g_write_handle = chr->val_handle;
        } else if (ble_uuid_cmp(&chr->uuid.u, &READ_UUID.u) == 0) {
            g_read_handle = chr->val_handle;
            g_read_props = chr->properties;
        }
        return 0;
    }
    if (error->status != BLE_HS_EDONE) {
        fail_connection("Characteristic discovery", error->status);
        return 0;
    }
    if (g_write_handle == 0 || g_read_handle == 0) {
        fail_connection("Finding Tesla's characteristics", BLE_HS_ENOENT);
        return 0;
    }
    if (g_read_end == 0) {
        g_read_end = g_svc_end;
    }

    int rc = ble_gattc_disc_all_dscs(conn_handle, g_read_handle, g_read_end, on_descriptor, nullptr);
    if (rc != 0) {
        fail_connection("Starting descriptor discovery", rc);
    }
    return 0;
}

int on_service(uint16_t conn_handle, const ble_gatt_error *error, const ble_gatt_svc *service, void *arg) {
    if (error->status == 0) {
        g_svc_start = service->start_handle;
        g_svc_end = service->end_handle;
        return 0;
    }
    if (error->status != BLE_HS_EDONE) {
        fail_connection("Service discovery", error->status);
        return 0;
    }
    if (g_svc_start == 0) {
        fail_connection("Finding Tesla's BLE service", BLE_HS_ENOENT);
        return 0;
    }

    int rc = ble_gattc_disc_all_chrs(conn_handle, g_svc_start, g_svc_end, on_characteristic, nullptr);
    if (rc != 0) {
        fail_connection("Starting characteristic discovery", rc);
    }
    return 0;
}

void start_discovery(uint16_t conn_handle) {
    int rc = ble_gattc_disc_svc_by_uuid(conn_handle, &SERVICE_UUID.u, on_service, nullptr);
    if (rc != 0) {
        fail_connection("Starting service discovery", rc);
    }
}

// Discovery starts only once the MTU exchange is done: ATT allows one request at a time
int on_mtu(uint16_t conn_handle, const ble_gatt_error *error, uint16_t mtu, void *arg) {
    if (error->status == BLE_HS_ENOTCONN) {
        return 0;
    }
    if (error->status != 0) {
        ESP_LOGW(TAG, "MTU exchange failed (%d), using the default MTU", error->status);
    }
    start_discovery(conn_handle);
    return 0;
}

int on_chunk_written(uint16_t conn_handle, const ble_gatt_error *error, ble_gatt_attr *attr, void *arg) {
    const auto link_id = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    post_event({EventType::TX_DONE, error->status, link_id, nullptr}, portMAX_DELAY);
    return 0;
}

bool is_car_advert(const ble_gap_disc_desc &disc) {
    ble_hs_adv_fields fields{};
    if (ble_hs_adv_parse_fields(&fields, disc.data, disc.length_data) != 0 || fields.name == nullptr) {
        return false;
    }
    // Accepts every name the car may use for this VIN, including "Tesla " + its last 6 characters
    const std::string name(reinterpret_cast<const char *>(fields.name), fields.name_len);
    return TeslaBLE::matches_vin(name, g_vin);
}

int gap_event(ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_DISC: {
            if (!is_car_advert(event->disc)) {
                return 0;
            }
            ESP_LOGI(TAG, "Found the car, connecting");
            ble_npl_callout_stop(&g_scan_retry);
            ble_gap_disc_cancel();
            int rc =
                ble_gap_connect(g_own_addr_type, &event->disc.addr, CONNECT_TIMEOUT_MS, nullptr, gap_event, nullptr);
            if (rc != 0) {
                ESP_LOGW(TAG, "Couldn't start connecting: %d", rc);
                start_scan();
            }
            return 0;
        }

        case BLE_GAP_EVENT_CONNECT: {
            if (event->connect.status != 0) {
                ESP_LOGW(TAG, "Connection failed: %d", event->connect.status);
                start_scan();
                return 0;
            }
            ble_npl_callout_stop(&g_scan_retry);
            g_link_ready = false;
            reset_gatt_state();
            g_conn_handle = event->connect.conn_handle;
            if (ble_gattc_exchange_mtu(event->connect.conn_handle, on_mtu, nullptr) != 0) {
                start_discovery(event->connect.conn_handle);
            }
            return 0;
        }

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGW(TAG, "Disconnected from the car (reason %d)", event->disconnect.reason);
            g_link_ready = false;
            g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            post_event({EventType::DISCONNECTED, 0, 0, nullptr}, portMAX_DELAY);
            start_scan();
            return 0;

        case BLE_GAP_EVENT_NOTIFY_RX: {
            if (event->notify_rx.attr_handle != g_read_handle) {
                return 0;
            }
            const uint16_t length = OS_MBUF_PKTLEN(event->notify_rx.om);
            auto *data = new std::vector<uint8_t>(length);
            if (ble_hs_mbuf_to_flat(event->notify_rx.om, data->data(), length, nullptr) != 0) {
                delete data;
                return 0;
            }
            post_event({EventType::RX, 0, 0, data}, 0);
            return 0;
        }

        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "MTU is now %u", static_cast<unsigned>(event->mtu.value));
            return 0;

        default:
            return 0;
    }
}

void start_scan() {
    if (ble_gap_conn_active() || g_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        return; // connecting or connected
    }
    ble_gap_disc_params params{};
    params.passive = 0;           // active scan, as the car's name may only be in its scan response
    params.filter_duplicates = 0; // the controller's filter can drop the scan response that has the name
    int rc = ble_gap_disc(g_own_addr_type, BLE_HS_FOREVER, &params, gap_event, nullptr);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "Couldn't start scanning (%d), retrying", rc);
        ble_npl_callout_reset(&g_scan_retry, ble_npl_time_ms_to_ticks32(SCAN_RETRY_MS));
        return;
    }
    ESP_LOGI(TAG, "Scanning for the car (%s)", g_adv_name.c_str());
}

void on_sync();

void on_scan_retry(ble_npl_event *event) {
    if (g_addr_ready) {
        start_scan();
    } else {
        on_sync();
    }
}

void on_sync() {
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) {
        rc = ble_hs_id_infer_auto(0, &g_own_addr_type);
    }
    if (rc != 0) {
        ESP_LOGW(TAG, "No usable BLE address (%d), retrying", rc);
        ble_npl_callout_reset(&g_scan_retry, ble_npl_time_ms_to_ticks32(SCAN_RETRY_MS));
        return;
    }
    g_addr_ready = true;
    start_scan();
}

void on_reset(int reason) { ESP_LOGW(TAG, "NimBLE reset, reason %d", reason); }

void host_task(void *param) {
    nimble_port_run(); // returns only if nimble_port_stop() is called
    nimble_port_freertos_deinit();
}

/* -------------------------------------------------------------------------- */
/* Adapters the library needs (used in vehicle_task only)                     */
/* -------------------------------------------------------------------------- */
class NvsStorage : public TeslaBLE::StorageAdapter {
  public:
    bool open() {
        opened_ = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle_) == ESP_OK;
        return opened_;
    }

    // True if something is stored under this name, even if its contents can't be used
    bool contains(const std::string &key) {
        const char *nvs_key = map_key(key);
        if (!opened_ || nvs_key == nullptr) {
            return false;
        }
        size_t size = 0;
        esp_err_t err = nvs_get_blob(handle_, nvs_key, nullptr, &size);
        return err == ESP_OK || err == ESP_ERR_NVS_TYPE_MISMATCH;
    }

    bool load(const std::string &key, std::vector<uint8_t> &buffer) override {
        const char *nvs_key = map_key(key);
        if (!opened_ || nvs_key == nullptr) {
            return false;
        }
        size_t size = 0;
        esp_err_t err = nvs_get_blob(handle_, nvs_key, nullptr, &size);
        if (err == ESP_OK) {
            buffer.resize(size);
            err = nvs_get_blob(handle_, nvs_key, buffer.data(), &size);
        }
        if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGE(TAG, "Couldn't read %s from NVS: %s", nvs_key, esp_err_to_name(err));
        }
        return err == ESP_OK;
    }

    bool save(const std::string &key, const std::vector<uint8_t> &buffer) override {
        const char *nvs_key = map_key(key);
        return opened_ && nvs_key != nullptr &&
               nvs_set_blob(handle_, nvs_key, buffer.data(), buffer.size()) == ESP_OK && nvs_commit(handle_) == ESP_OK;
    }

    bool remove(const std::string &key) override {
        const char *nvs_key = map_key(key);
        return opened_ && nvs_key != nullptr && nvs_erase_key(handle_, nvs_key) == ESP_OK &&
               nvs_commit(handle_) == ESP_OK;
    }

  private:
    // NVS key names are limited to 15 characters
    static const char *map_key(const std::string &key) {
        if (key == PRIVATE_KEY || key == "session_vcsec") {
            return key.c_str();
        }
        if (key == "session_infotainment") {
            return "session_info";
        }
        ESP_LOGW(TAG, "Unknown storage key: %s", key.c_str());
        return nullptr;
    }

    nvs_handle_t handle_ = 0;
    bool opened_ = false;
};

// Sends the library's framed messages to the car as GATT writes, one chunk at a time
class NimbleLink : public TeslaBLE::BleAdapter {
  public:
    bool write(const std::vector<uint8_t> &data) override {
        if (!link_usable_()) {
            return false;
        }

        uint16_t mtu = ble_att_mtu(g_conn_handle);
        if (mtu < BLE_ATT_MTU_DFLT) {
            mtu = BLE_ATT_MTU_DFLT;
        }
        const size_t chunk_size = mtu - 3; // ATT write header is 3 bytes
        for (size_t offset = 0; offset < data.size(); offset += chunk_size) {
            const size_t length = std::min(chunk_size, data.size() - offset);
            chunks_.emplace_back(data.begin() + offset, data.begin() + offset + length);
        }

        return busy_ || send_next_();
    }

    void on_connected(uint32_t link_id) {
        clear();
        active_link_id_ = link_id;
    }

    void on_disconnected() {
        clear();
        active_link_id_ = 0;
    }

    // Close the link so the car and the library both start again from a clean state
    void disconnect() override {
        clear();
        if (link_usable_()) {
            ble_gap_terminate(g_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }

    void on_write_done(int status, uint32_t link_id) {
        if (!busy_ || link_id != active_link_id_) {
            return; // a write from a link that has since gone
        }
        if (status == BLE_HS_ENOTCONN) {
            clear(); // the link dropped; DISCONNECTED follows
            return;
        }
        if (status != 0) {
            drop_link_("Write to the car", status);
            return;
        }
        chunks_.pop_front();
        send_next_();
    }

  private:
    // The vehicle task has seen CONNECTED for the link that is up now
    bool link_usable_() const { return active_link_id_ != 0 && g_link_ready && g_link_id == active_link_id_; }

    void clear() {
        chunks_.clear();
        busy_ = false;
    }

    bool send_next_() {
        busy_ = false;
        // Read the handles before checking the link, so a link that changes in between fails the check
        const uint16_t conn_handle = g_conn_handle;
        const uint16_t write_handle = g_write_handle;
        if (chunks_.empty() || !link_usable_() || write_handle == 0) {
            chunks_.clear();
            return false;
        }
        const std::vector<uint8_t> &chunk = chunks_.front();
        void *tag = reinterpret_cast<void *>(static_cast<uintptr_t>(active_link_id_));
        int rc = ble_gattc_write_flat(conn_handle, write_handle, chunk.data(), chunk.size(), on_chunk_written, tag);
        if (rc == BLE_HS_ENOTCONN) {
            clear(); // the link dropped; DISCONNECTED follows
            return false;
        }
        if (rc != 0) {
            drop_link_("Starting a write", rc);
            return false;
        }
        busy_ = true;
        return true;
    }

    // The car may now hold part of a frame, so reconnect to reset its reassembly
    void drop_link_(const char *what, int status) {
        ESP_LOGW(TAG, "%s failed (%d), reconnecting", what, status);
        clear();
        if (link_usable_()) {
            ble_gap_terminate(g_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }

    std::deque<std::vector<uint8_t>> chunks_;
    bool busy_ = false;
    uint32_t active_link_id_ = 0;
};

/* -------------------------------------------------------------------------- */
/* Vehicle task                                                               */
/* -------------------------------------------------------------------------- */
TeslaBLE::Command::OperationResultCallback log_result(const char *name) {
    return [name](TeslaBLE::OperationResult result) {
        if (result.is_failure()) {
            ESP_LOGE(TAG, "%s failed: %s", name, result.error() ? result.error()->message().c_str() : "unknown error");
        } else {
            ESP_LOGI(TAG, "%s done", name);
        }
    };
}

class VehicleRunner {
  public:
    void run() {
        // Open storage first: the Vehicle constructor loads the saved key from it
        if (!storage_->open()) {
            ESP_LOGE(TAG, "Couldn't open NVS namespace %s, the car key won't be saved", NVS_NAMESPACE);
        }
        vehicle_ = std::make_unique<TeslaBLE::Vehicle>(link_, storage_);
        vehicle_->set_vin(g_vin);
        vehicle_->set_key_not_paired_callback([this]() {
            key_not_paired_ = true;
            key_rejected_ = true;
        });
        vehicle_->set_vehicle_status_callback([this](const VCSEC_VehicleStatus &s) { on_vehicle_status_(s); });

        while (true) {
            Event event;
            TickType_t wait = LOOP_PERIOD;
            while (xQueueReceive(g_events, &event, wait) == pdTRUE) {
                wait = 0; // drain anything else that's waiting
                handle_(event);
            }
            vehicle_->loop();

            // The library drops its own session after some failures (an auth timeout, say) while
            // the BLE link stays up. Reconnect so both sides start clean, as ESPHome does.
            if (g_connected && !vehicle_->is_connected() && !reconnecting_) {
                reconnecting_ = true;
                ESP_LOGW(TAG, "The library reset its session, reconnecting");
                link_->disconnect();
            }

            // Act on callback flags here, not inside the library's callbacks
            if (key_not_paired_) {
                key_not_paired_ = false;
                start_pairing_();
            }
            if (check_key_) {
                check_key_ = false;
                last_vcsec_poll_ms_ = now_ms(); // the key check is a security poll too
                vehicle_->vcsec_poll(TeslaBLE::WakePolicy::NO_WAKE_SKIP, [this](TeslaBLE::OperationResult result) {
                    if (result.is_success()) {
                        ESP_LOGI(TAG, "Key check done");
                        key_rejected_ = false; // the car knows our key again, so state polls can resume
                    } else if (result.is_failure()) {
                        ESP_LOGE(TAG, "Key check failed: %s",
                                 result.error() ? result.error()->message().c_str() : "unknown error");
                    }
                });
            }
            if (pairing_retry_pending_ && g_connected && retry_due_()) {
                start_pairing_();
            }
            poll_state_();
        }
    }

  private:
    // Asks the security controller for lock and sleep state when due. Never wakes the car.
    void poll_state_() {
        if (!g_connected || !vehicle_->is_connected() || !vehicle_->has_private_key() || key_rejected_ ||
            pairing_started_ || vehicle_->pending_command_count() > 0) {
            return;
        }
        const uint32_t now = now_ms();
        if (now - last_vcsec_poll_ms_ >= VCSEC_POLL_MS) {
            last_vcsec_poll_ms_ = now;
            vehicle_->vcsec_poll(TeslaBLE::WakePolicy::NO_WAKE_SKIP);
        }
    }

    void on_vehicle_status_(const VCSEC_VehicleStatus &s) {
        const std::optional<bool> asleep = TeslaBLE::state_text::sleep_status(static_cast<int>(s.vehicleSleepStatus));
        state_.sleep_known = asleep.has_value();
        state_.asleep = asleep.value_or(false);

        // lock_status() is true when the car is unlocked
        const std::optional<bool> unlocked = TeslaBLE::state_text::lock_status(static_cast<int>(s.vehicleLockState));
        state_.lock_known = unlocked.has_value();
        state_.locked = unlocked.has_value() && !*unlocked;
        publish_state_();
    }

    void publish_state_() const {
        const vehicle_ble_state_cb_t cb = g_state_cb.load();
        if (cb != nullptr) {
            cb(&state_);
        }
    }

    void handle_(const Event &event) {
        switch (event.type) {
            case EventType::CONNECTED:
                g_connected = true;
                link_->on_connected(event.link_id);
                vehicle_->set_connected(true);
                if (vehicle_->has_private_key()) {
                    check_key_ = true; // the car reports key-not-paired if it doesn't know this key
                } else {
                    start_pairing_();
                }
                ESP_LOGI(TAG, "Vehicle task stack headroom: %u bytes",
                         static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
                break;

            case EventType::DISCONNECTED:
                // Pairing attempts and the retry time carry over, so a link that keeps dropping
                // can't prompt the car more often than the retry limits allow
                g_connected = false;
                link_->on_disconnected();
                vehicle_->set_connected(false);
                reconnecting_ = false;
                state_.sleep_known = false; // unknown until the first status after reconnecting
                state_.lock_known = false;
                last_vcsec_poll_ms_ = 0;
                publish_state_();
                break;

            case EventType::RX:
                if (g_connected) {
                    vehicle_->on_rx_data(*event.data);
                }
                delete event.data;
                break;

            case EventType::TX_DONE:
                link_->on_write_done(event.status, event.link_id);
                break;

            case EventType::COMMAND:
                send_command_(event.cmd, event.value);
                break;
        }
    }

    // cmd and value were checked when the command was queued
    void send_command_(vehicle_ble_cmd_t cmd, int32_t value) {
        const char *name = command_name(cmd);
        if (!g_connected) {
            ESP_LOGW(TAG, "Not connected to the car, ignoring %s", name);
            return;
        }
        const bool on = value != 0;
        auto done = log_result(name);
        switch (cmd) {
            case VEHICLE_BLE_CMD_LOCK:
                vehicle_->lock(done);
                break;
            case VEHICLE_BLE_CMD_UNLOCK:
                vehicle_->unlock(done);
                break;
            case VEHICLE_BLE_CMD_OPEN_TRUNK:
                vehicle_->open_trunk(done);
                break;
            case VEHICLE_BLE_CMD_OPEN_FRUNK:
                vehicle_->open_frunk(done);
                break;
            case VEHICLE_BLE_CMD_OPEN_CHARGE_PORT:
                vehicle_->open_charge_port(done);
                break;
            case VEHICLE_BLE_CMD_CLOSE_CHARGE_PORT:
                vehicle_->close_charge_port(done);
                break;
            case VEHICLE_BLE_CMD_VENT_WINDOWS:
                vehicle_->vent_windows(done);
                break;
            case VEHICLE_BLE_CMD_CLOSE_WINDOWS:
                vehicle_->close_windows(done);
                break;
            case VEHICLE_BLE_CMD_CLIMATE:
                vehicle_->set_climate(on, done);
                break;
            case VEHICLE_BLE_CMD_CLIMATE_TEMP:
                vehicle_->set_climate_temp(static_cast<float>(value) / 10.0f, done);
                break;
            case VEHICLE_BLE_CMD_DEFROST:
                vehicle_->set_preconditioning_max(on, done);
                break;
            case VEHICLE_BLE_CMD_STEERING_WHEEL_HEAT:
                vehicle_->set_steering_wheel_heat(on, done);
                break;
            case VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT:
                vehicle_->set_seat_heater(TeslaBLE::SeatPosition::FRONT_LEFT, value, done);
                break;
            case VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT:
                vehicle_->set_seat_heater(TeslaBLE::SeatPosition::FRONT_RIGHT, value, done);
                break;
            case VEHICLE_BLE_CMD_MEDIA_PLAY_PAUSE:
                vehicle_->media_toggle_playback(done);
                break;
            case VEHICLE_BLE_CMD_MEDIA_NEXT:
                vehicle_->media_next_track(done);
                break;
            case VEHICLE_BLE_CMD_MEDIA_PREVIOUS:
                vehicle_->media_previous_track(done);
                break;
            case VEHICLE_BLE_CMD_VOLUME_UP:
                vehicle_->media_volume_up(done);
                break;
            case VEHICLE_BLE_CMD_VOLUME_DOWN:
                vehicle_->media_volume_down(done);
                break;
        }
    }

    bool retry_due_() const { return static_cast<int32_t>(xTaskGetTickCount() - pairing_retry_at_) >= 0; }

    void start_pairing_() {
        if (pairing_started_ || !g_connected || pairing_attempts_ >= MAX_PAIRING_ATTEMPTS) {
            return;
        }
        if (pairing_retry_pending_ && !retry_due_()) {
            return; // the main loop retries once the gap has passed
        }
        // Pairing without a loaded key creates a new one and saves it over the stored one
        if (!vehicle_->has_private_key() && storage_->contains(PRIVATE_KEY)) {
            ESP_LOGE(TAG, "A saved car key exists but couldn't be loaded. Not replacing it. To reset, run "
                          "'idf.py -p PORT erase-flash flash', then pair with the car again.");
            pairing_attempts_ = MAX_PAIRING_ATTEMPTS; // don't try, or repeat this message, until a reboot
            return;
        }
        pairing_started_ = true;
        pairing_retry_pending_ = false;
        pairing_attempts_++;
        ESP_LOGW(TAG, "This device isn't paired with the car. Tap your key card on the centre console to approve it.");
        vehicle_->pair(Keys_Role_ROLE_DRIVER, [this](TeslaBLE::OperationResult result) {
            pairing_started_ = false;
            if (!result.is_failure()) {
                ESP_LOGI(TAG, "Paired with the car");
                pairing_attempts_ = 0;
                key_rejected_ = false;
                check_key_ = true;
                return;
            }
            const char *reason = result.error() ? result.error()->message().c_str() : "unknown error";
            if (pairing_attempts_ < MAX_PAIRING_ATTEMPTS) {
                ESP_LOGE(TAG, "Pairing failed: %s. Trying again in %u seconds, once connected.", reason,
                         static_cast<unsigned>(pdTICKS_TO_MS(PAIRING_RETRY_DELAY) / 1000));
                pairing_retry_pending_ = true;
                pairing_retry_at_ = xTaskGetTickCount() + PAIRING_RETRY_DELAY;
            } else {
                ESP_LOGE(TAG, "Pairing failed: %s. Giving up; restart the device to try again.", reason);
            }
        });
    }

    std::shared_ptr<NvsStorage> storage_ = std::make_shared<NvsStorage>();
    std::shared_ptr<NimbleLink> link_ = std::make_shared<NimbleLink>();
    std::unique_ptr<TeslaBLE::Vehicle> vehicle_;
    bool key_not_paired_ = false;
    bool check_key_ = false;
    bool reconnecting_ = false;    // asked to drop the link; cleared on DISCONNECTED
    bool pairing_started_ = false; // a pairing request is in progress
    bool pairing_retry_pending_ = false;
    int pairing_attempts_ = 0; // since boot or the last successful pairing
    TickType_t pairing_retry_at_ = 0;
    bool key_rejected_ = false; // the car doesn't know our key; no state polls until paired

    // Lock and sleep state, and when it was last asked for
    vehicle_ble_state_t state_ = {};
    uint32_t last_vcsec_poll_ms_ = 0;
};

void vehicle_task(void *param) {
    // Built here rather than at startup so the library's work runs on this task's stack
    VehicleRunner runner;
    runner.run();
}

} // namespace

extern "C" esp_err_t vehicle_ble_start(const char *vin) {
    if (g_events != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (vin == nullptr || std::strlen(vin) != 17) {
        ESP_LOGE(TAG, "The VIN must be 17 characters. Set it in main/vehicle_config.h");
        return ESP_ERR_INVALID_ARG;
    }

    g_vin = vin;
    g_adv_name = TeslaBLE::get_vin_advertisement_name(g_vin);
    if (g_adv_name.empty()) {
        ESP_LOGE(TAG, "Couldn't work out the car's BLE name");
        return ESP_FAIL;
    }

    QueueHandle_t events = xQueueCreate(EVENT_QUEUE_LENGTH, sizeof(Event));
    if (events == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE init failed: %s", esp_err_to_name(err));
        vQueueDelete(events);
        return err;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    if (!g_scan_retry_ready) { // there is no deinit to pair with, so set it up only once
        ble_npl_callout_init(&g_scan_retry, nimble_port_get_dflt_eventq(), on_scan_retry, nullptr);
        g_scan_retry_ready = true;
    }

    // Start the consumer before NimBLE can post events
    g_events = events;
    if (xTaskCreatePinnedToCore(vehicle_task, "Vehicle_BLE", VEHICLE_TASK_STACK, nullptr, VEHICLE_TASK_PRIORITY,
                                nullptr, 1) != pdPASS) {
        g_events = nullptr;
        vQueueDelete(events);
        nimble_port_deinit();
        return ESP_ERR_NO_MEM;
    }
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

extern "C" bool vehicle_ble_is_connected(void) { return g_connected; }

extern "C" esp_err_t vehicle_ble_command(vehicle_ble_cmd_t cmd, int32_t value) {
    if (command_name(cmd) == nullptr) {
        ESP_LOGE(TAG, "Unknown command %d", static_cast<int>(cmd));
        return ESP_ERR_INVALID_ARG;
    }
    if (!command_value_ok(cmd, value)) {
        ESP_LOGE(TAG, "%s: value %ld is out of range", command_name(cmd), static_cast<long>(value));
        return ESP_ERR_INVALID_ARG;
    }
    if (g_events == nullptr || !g_connected) {
        return ESP_ERR_INVALID_STATE;
    }
    Event event{EventType::COMMAND, 0, 0, nullptr};
    event.cmd = cmd;
    event.value = value;
    return post_event(event, COMMAND_POST_TIMEOUT) ? ESP_OK : ESP_ERR_TIMEOUT;
}

extern "C" void vehicle_ble_set_state_callback(vehicle_ble_state_cb_t cb) { g_state_cb = cb; }
