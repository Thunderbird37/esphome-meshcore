#pragma once
#include "esphome/core/defines.h"
#ifdef USE_MESHCORE_OBSERVER

#include "observer_wire.h"
#include <atomic>
#include <cstdint>
#include <string>
#include <Identity.h>
#include <mqtt_client.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace esphome::meshcore {

// The radio task only attempts a zero-wait queue send. TLS, signing, JSON,
// DNS, connection management and MQTT writes are confined to background tasks.
class Observer {
 public:
  void configure(const std::string &iata, const std::string &host, bool own_adverts) {
    iata_ = iata;
    host_ = host;
    own_adverts_ = own_adverts;
  }
  bool publishes_own_adverts() const { return enabled() && own_adverts_; }
  bool connected() const { return connected_.load(); }
  void update_stats(const observer_wire::HardwareStats &stats) {
    portENTER_CRITICAL(&stats_lock_);
    stats_ = stats;
    portEXIT_CRITICAL(&stats_lock_);
  }
  bool enabled() const { return !iata_.empty(); }
  void start(const mesh::LocalIdentity &id, const std::string &name,
             const std::string &version, const std::string &radio, uint32_t min_epoch);
  void capture(float snr, float rssi, const uint8_t *raw, int len, bool tx = false);
  void shutdown() { stopping_.store(true); }
 private:
  struct Record {
    uint32_t epoch;
    float snr, rssi;
    uint8_t len;
    bool tx;
    uint8_t raw[255];
  };
  static void task_entry(void *arg);
  static void event(void *arg, esp_event_base_t, int32_t event_id, void *data);
  void run();
  void pause(uint32_t ms);
  bool publish(esp_mqtt_client_handle_t client, const std::string &topic, const std::string &json);
  std::string status(const char *state, uint32_t epoch);
  std::string packet(const Record &r) const;
  bool enough_heap() const;

  const mesh::LocalIdentity *identity_{nullptr};  // stable after mesh init; never exported
  std::string iata_, host_, name_, version_, radio_, pubkey_, base_topic_;
  portMUX_TYPE stats_lock_ = portMUX_INITIALIZER_UNLOCKED;
  observer_wire::HardwareStats stats_{};
  QueueHandle_t queue_{nullptr};
  bool started_{false}, attempted_{false}, own_adverts_{false};
  uint32_t last_start_attempt_{0}, min_epoch_{0};
  std::atomic<bool> connected_{false}, failed_{false}, stopping_{false};
  std::atomic<uint32_t> seen_{0}, dropped_{0}, published_{0};
};

}  // namespace esphome::meshcore
#endif
