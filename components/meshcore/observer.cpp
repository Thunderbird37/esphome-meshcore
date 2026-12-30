#include "observer.h"
#ifdef USE_MESHCORE_OBSERVER

#include "observer_wire.h"
#include "contact_safety.h"
#include <helpers/AdvertDataHelpers.h>
#include "esphome/core/log.h"
#include <Packet.h>
#include <esp_crt_bundle.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace esphome::meshcore {
namespace ow = observer_wire;
static const char *const TAG = "meshcore.observer";

static uint32_t monotonic_ms() { return uint32_t(esp_timer_get_time() / 1000ULL); }

static std::string time_string(uint32_t epoch, const char *fmt) {
  time_t t = epoch;
  struct tm utc{};
  char buf[32]{};
  if (!gmtime_r(&t, &utc) || !strftime(buf, sizeof(buf), fmt, &utc)) return "";
  return buf;
}

static std::string decimal(float v) {
  if (!std::isfinite(v)) return "Unknown";
  char buf[32];
  snprintf(buf, sizeof(buf), "%.2f", double(v));
  return buf;
}

bool Observer::enough_heap() const {
  // Conservative starting headroom for one TLS connection on classic ESP32.
  // Never start TLS if the existing radio/HA/companion workload is low on RAM.
  constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  return heap_caps_get_free_size(caps) >= 48U * 1024U &&
      heap_caps_get_largest_free_block(caps) >= 20U * 1024U;
}

void Observer::start(const mesh::LocalIdentity &id, const std::string &name,
                     const std::string &version, const std::string &radio, uint32_t min_epoch) {
  if (!enabled() || started_ || stopping_.load()) return;
  const uint32_t now = monotonic_ms();
  if (attempted_ && now - last_start_attempt_ < 60000U) return;
  attempted_ = true;
  last_start_attempt_ = now;
  if (!enough_heap()) {
    ESP_LOGW(TAG, "Observer deferred: insufficient internal heap");
    return;
  }
  identity_ = &id;
  name_ = name;
  version_ = version;
  radio_ = radio;
  min_epoch_ = min_epoch;
  pubkey_ = ow::hex(id.pub_key, 32);
  base_topic_ = "meshcore/" + iata_ + "/" + pubkey_;
  if (!queue_) queue_ = xQueueCreate(8, sizeof(Record));
  if (!queue_) {
    ESP_LOGW(TAG, "Observer queue allocation failed; radio unchanged");
    return;
  }
  if (xTaskCreate(task_entry, "mc_observer", 6144, this, 1, nullptr) != pdPASS) {
    vQueueDelete(queue_);
    queue_ = nullptr;
    ESP_LOGW(TAG, "Observer task allocation failed; radio unchanged");
    return;
  }
  started_ = true;
}

void Observer::capture(float snr, float rssi, const uint8_t *raw, int len, bool tx) {
  if (!enabled() || !raw || len <= 0 || len > 255) return;
  ++seen_;
  if (!queue_ || !connected_.load() || stopping_.load()) { ++dropped_; return; }
  const time_t epoch = std::time(nullptr);
  if (epoch < min_epoch_) { ++dropped_; return; }
  Record r{};
  r.epoch = uint32_t(epoch);
  r.snr = snr;
  r.rssi = rssi;
  r.len = uint8_t(len);
  r.tx = tx;
  memcpy(r.raw, raw, len);
  // Prioritize the occasional self-advert over RX backlog, still zero-wait.
  if ((tx ? xQueueSendToFront(queue_, &r, 0) : xQueueSend(queue_, &r, 0)) != pdTRUE) ++dropped_;
}

void Observer::task_entry(void *arg) {
  static_cast<Observer *>(arg)->run();
  vTaskDelete(nullptr);
}

void Observer::event(void *arg, esp_event_base_t, int32_t event_id, void *data) {
  auto *self = static_cast<Observer *>(arg);
  switch (event_id) {
    case MQTT_EVENT_CONNECTED:
      self->connected_.store(true);
      break;
    case MQTT_EVENT_PUBLISHED:
      // Only our TX advertisements use QoS 1; PUBACK is transport confirmation,
      // not confirmation of ingestion by the Analyzer application.
      ESP_LOGI(TAG, "Own TX advert acknowledged by MQTT broker");
      break;
    case MQTT_EVENT_DISCONNECTED:
      self->connected_.store(false);
      self->failed_.store(true);
      break;
    case MQTT_EVENT_ERROR: {
      auto *event = static_cast<esp_mqtt_event_handle_t>(data);
      if (event && event->error_handle) {
        ESP_LOGW(TAG, "MQTT error type=%d connack=%d",
            int(event->error_handle->error_type), int(event->error_handle->connect_return_code));
      }
      self->connected_.store(false);
      self->failed_.store(true);
      break;
    }
    default: break;  // publish-only: never subscribe or accept remote commands
  }
}

void Observer::pause(uint32_t ms) {
  for (uint32_t elapsed = 0; elapsed < ms && !stopping_.load(); elapsed += 250U)
    vTaskDelay(pdMS_TO_TICKS(250));
}

bool Observer::publish(esp_mqtt_client_handle_t client, const std::string &topic, const std::string &json) {
  if (!connected_.load() || json.empty()) return false;
  // QoS 0 avoids an ever-growing MQTT retransmission/outbox backlog. Any
  // network blocking happens only on this low-priority worker.
  return esp_mqtt_client_publish(client, topic.c_str(), json.c_str(),
      int(json.size()), 0, 0) >= 0;
}

static const char *reset_token() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "ext";
    case ESP_RST_SW: return "sw";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

std::string Observer::status(const char *state, uint32_t epoch) {
  std::string json = "{\"origin\":" + ow::quote(name_) + ",\"origin_id\":" + ow::quote(pubkey_) +
      ",\"status\":" + ow::quote(state) + ",\"timestamp\":" +
      ow::quote(time_string(epoch, "%Y-%m-%dT%H:%M:%SZ")) +
      ",\"model\":\"ESP32\",\"firmware_version\":" + ow::quote(version_) +
      ",\"radio\":" + ow::quote(radio_) +
      ",\"client_version\":\"esphome-meshcore\"";
  // A last-will/offline message must not present stale counters as live stats.
  if (strcmp(state, "online") == 0) {
    ow::HardwareStats stats;
    portENTER_CRITICAL(&stats_lock_);
    stats = stats_;
    portEXIT_CRITICAL(&stats_lock_);
    if (stats.valid) json += ",\"repeat\":" + ow::quote(stats.forwarding ? "on" : "off");
    constexpr uint32_t caps = MALLOC_CAP_INTERNAL;
    json += ",\"stats\":" + ow::hardware_stats(stats, uint64_t(esp_timer_get_time() / 1000000ULL),
        heap_caps_get_free_size(caps), heap_caps_get_minimum_free_size(caps),
        heap_caps_get_largest_free_block(caps), queue_ ? uxQueueMessagesWaiting(queue_) : 0,
        reset_token());
  }
  return json + "}";
}

std::string Observer::packet(const Record &r) const {
  ow::Frame f;
  if (!ow::parse(r.raw, r.len, f)) return "";
  mesh::Packet packet;
  if (!packet.readFrom(r.raw, r.len)) return "";
  uint8_t hash[MAX_HASH_SIZE]{};
  packet.calculatePacketHash(hash);
  static constexpr const char *routes[]{"F", "F", "D", "T"};
  std::string origin = name_;
  if (r.tx) {
    constexpr size_t advert_prefix = PUB_KEY_SIZE + 4 + 64;
    if (f.type != PAYLOAD_TYPE_ADVERT || packet.payload_len <= advert_prefix ||
        memcmp(packet.payload, identity_->pub_key, PUB_KEY_SIZE) != 0 ||
        !contact_safety::valid_advert(packet.payload + advert_prefix,
            packet.payload_len - advert_prefix, MAX_ADVERT_DATA_SIZE)) return "";
    AdvertDataParser advert(packet.payload + advert_prefix, uint8_t(packet.payload_len - advert_prefix));
    if (!advert.isValid() || !advert.hasName()) return "";
    origin = advert.getName();  // snapshot the actual signed name, not the boot-time label
  }
  std::string json = "{\"origin\":" + ow::quote(origin) + ",\"origin_id\":" + ow::quote(pubkey_) +
      ",\"type\":\"PACKET\",\"direction\":" + ow::quote(r.tx ? "tx" : "rx") + ",\"timestamp\":" +
      ow::quote(time_string(r.epoch, "%Y-%m-%dT%H:%M:%SZ")) +
      ",\"time\":" + ow::quote(time_string(r.epoch, "%H:%M:%S")) +
      ",\"date\":" + ow::quote(time_string(r.epoch, "%d/%m/%Y")) +
      ",\"len\":" + ow::quote(std::to_string(r.len)) +
      ",\"packet_type\":" + ow::quote(std::to_string(f.type)) +
      ",\"route\":" + ow::quote(routes[f.route]) +
      ",\"payload_len\":" + ow::quote(std::to_string(f.payload_len)) +
      ",\"raw\":" + ow::quote(ow::hex(r.raw, r.len)) +
      ",\"hash\":" + ow::quote(ow::hex(hash, sizeof(hash)));
  // Match upstream MQTTMessageBuilder: TX has no receive signal measurements.
  if (!r.tx) json += ",\"SNR\":" + ow::quote(decimal(r.snr)) + ",\"RSSI\":" + ow::quote(decimal(r.rssi));
  if (f.route == 2 || f.route == 3) {
    std::string path;
    for (unsigned i = 0; i < f.count; ++i) {
      if (i) path += ',';
      path += ow::hex(r.raw + f.path_offset + i * f.width, f.width);
    }
    json += ",\"path\":" + ow::quote(path);
  }
  return json + "}";
}

void Observer::run() {
  const std::string uri = "wss://" + host_ + ":443/mqtt";
  const std::string user = "v1_" + pubkey_;
  const std::string client_id = "mc-" + pubkey_.substr(0, 20);
  const std::string status_topic = base_topic_ + "/status";
  const std::string packet_topic = base_topic_ + "/packets";
  uint32_t backoff = 10000U;
  while (!stopping_.load()) {
    const time_t epoch = std::time(nullptr);
    if (epoch < min_epoch_ || !enough_heap()) {
      ESP_LOGW(TAG, "Observer waiting for trusted time or TLS heap headroom");
      pause(60000U);
      continue;
    }
    // Sign inside the ESP32 using its existing persisted mesh identity.
    // The secret key never needs to be copied, exported or logged.
    const std::string jwt = ow::token(pubkey_, host_, uint32_t(epoch),
        [this](uint8_t *sig, const uint8_t *msg, size_t len) {
          identity_->sign(sig, msg, int(len));
        });
    const std::string will = status("offline", uint32_t(epoch));
    esp_mqtt_client_config_t cfg{};
    cfg.broker.address.uri = uri.c_str();
    cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.credentials.username = user.c_str();
    cfg.credentials.client_id = client_id.c_str();
    cfg.credentials.authentication.password = jwt.c_str();
    cfg.session.protocol_ver = MQTT_PROTOCOL_V_3_1_1;
    cfg.session.keepalive = 60;
    cfg.session.last_will.topic = status_topic.c_str();
    cfg.session.last_will.msg = will.c_str();
    cfg.session.last_will.msg_len = int(will.size());
    cfg.network.disable_auto_reconnect = true;  // new signed token on every reconnect
    cfg.network.timeout_ms = 5000;
    cfg.task.stack_size = 6144;
    cfg.buffer.size = 2048;
    cfg.buffer.out_size = 2048;
    cfg.outbox.limit = 4096;
    connected_.store(false);
    failed_.store(false);
    auto client = esp_mqtt_client_init(&cfg);
    bool started = client && esp_mqtt_client_register_event(client, MQTT_EVENT_ANY, event, this) == ESP_OK &&
        esp_mqtt_client_start(client) == ESP_OK;
    const uint32_t created = monotonic_ms();
    if (started) {
      while (!connected_.load() && !failed_.load() && !stopping_.load() &&
             monotonic_ms() - created < 20000U) pause(250);
      if (connected_.load() && !stopping_.load()) {
        ESP_LOGI(TAG, "MQTT observer connected to %s", host_.c_str());
        backoff = 10000U;
        uint32_t last_status = monotonic_ms() - 60000U;
        while (connected_.load() && !failed_.load() && !stopping_.load() &&
               monotonic_ms() - created < 1800000U) {
          const uint32_t now = monotonic_ms();
          if (now - last_status >= 60000U) {
            last_status = now;
            if (!publish(client, status_topic, status("online", uint32_t(std::time(nullptr))))) break;
            ESP_LOGD(TAG, "Observer seen=%u published=%u dropped=%u",
                unsigned(seen_.load()), unsigned(published_.load()), unsigned(dropped_.load()));
          }
          Record r{};
          if (xQueueReceive(queue_, &r, pdMS_TO_TICKS(250)) == pdTRUE) {
            const std::string json = packet(r);
            if (json.empty()) { ++dropped_; continue; }
            if (r.tx) {
              if (!connected_.load() || esp_mqtt_client_publish(client, packet_topic.c_str(),
                      json.c_str(), int(json.size()), 1, 0) < 0) { ++dropped_; break; }
              ESP_LOGI(TAG, "Own TX advert submitted to MQTT (QoS 1)");
            } else if (!publish(client, packet_topic, json)) { ++dropped_; break; }
            ++published_;
          }
        }
        if (connected_.load()) publish(client, status_topic, status("offline", uint32_t(std::time(nullptr))));
      }
      connected_.store(false);
      esp_mqtt_client_stop(client);
    }
    connected_.store(false);
    if (client) esp_mqtt_client_destroy(client);
    const auto pending = uxQueueMessagesWaiting(queue_);
    dropped_.fetch_add(uint32_t(pending));
    xQueueReset(queue_);
    if (!stopping_.load()) {
      ESP_LOGI(TAG, "Observer disconnected; retry in %u s", unsigned(backoff / 1000));
      pause(backoff);
      backoff = backoff < 150000U ? backoff * 2 : 300000U;
    }
  }
}

}  // namespace esphome::meshcore
#endif
