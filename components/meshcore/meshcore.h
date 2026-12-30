#pragma once

#include <memory>
#include "contact_safety.h"
#include "observer.h"
#include <string>
#include <vector>
#include <esp_timer.h>

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

// MeshCore + helpers. Pulled in from PlatformIO via lib_deps.
#include <SPI.h>
#include <Mesh.h>
#include <helpers/ArduinoHelpers.h>
#include <helpers/ChannelDetails.h>
#include <helpers/ESP32Board.h>
#include <helpers/SimpleMeshTables.h>
#include <helpers/StaticPoolPacketManager.h>
#include <helpers/TxtDataHelpers.h>
#include <helpers/TransportKeyStore.h>

// Radio variant selection. Exactly one of USE_SX1262 / USE_SX1276 is
// defined by the Python side based on `radio:`.
#if defined(USE_SX1262)
#include <helpers/radiolib/CustomSX1262.h>
#include <helpers/radiolib/CustomSX1262Wrapper.h>
#elif defined(USE_SX1276)
#include <helpers/radiolib/CustomSX1276.h>
#include <helpers/radiolib/CustomSX1276Wrapper.h>
#else
#error "meshcore: no radio variant selected (USE_SX1262 / USE_SX1276 must be defined)"
#endif

#include "esphome/core/preferences.h"
#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

namespace esphome {
namespace meshcore {

class MeshCoreComponent;

// Independent mesh clock; RF traffic must not modify ESPHome's wall clock.
class StationRTCClock : public mesh::RTCClock {
 public:
  uint32_t getCurrentTime() override {
    return epoch_ + static_cast<uint32_t>((esp_timer_get_time() - started_us_) / 1000000LL);
  }
  void setCurrentTime(uint32_t ts) override { epoch_ = ts; started_us_ = esp_timer_get_time(); }
  void resetTrusted(uint32_t ts) { *this = StationRTCClock{}; setCurrentTime(ts); }
 private:
  uint32_t epoch_{1715770351U};
  int64_t started_us_{0};
};

// Observe actual RadioLib return values without changing RX behavior.
struct RadioRxDiagnostics {
  uint32_t crc{0}, header{0}, spi{0}, other{0}, start{0};
  int16_t last_error{0};
  uint32_t last_error_ms{0}, last_log_ms{0}, suppressed{0};
  bool has_error{false}, logged{false};
  void record(int16_t error, bool starting);
};

template<class Base> class DiagnosticRadio : public Base {
 public:
  using Base::Base;
  using Base::readData;
  using Base::startReceive;
  RadioRxDiagnostics diagnostics;
  int16_t readData(uint8_t *data, size_t len) override {
    const int16_t result = Base::readData(data, len);
    diagnostics.record(result, false);
    return result;
  }
  int16_t startReceive() override {
    const int16_t result = Base::startReceive();
    diagnostics.record(result, true);
    return result;
  }
};

#if defined(USE_SX1262)
// Count observed assertions; never acknowledge IRQs on the monitor's behalf.
class MonitorSX1262 : public DiagnosticRadio<CustomSX1262> {
 public:
  using DiagnosticRadio<CustomSX1262>::DiagnosticRadio;
  uint32_t irq_counts[6]{};
  bool observe_rx{false};
  bool reference_mode{false};
  uint32_t seen_irq{0};
  uint32_t getIrqFlags() override {
    const uint32_t flags = CustomSX1262::getIrqFlags();
    if (observe_rx) {
      const uint32_t mask[] = {RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED, RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID,
          RADIOLIB_SX126X_IRQ_HEADER_VALID, RADIOLIB_SX126X_IRQ_HEADER_ERR,
          RADIOLIB_SX126X_IRQ_CRC_ERR, RADIOLIB_SX126X_IRQ_RX_DONE};
      const uint32_t fresh = flags & ~seen_irq;
      for (size_t i = 0; i < 6; ++i) if (fresh & mask[i]) ++irq_counts[i];
      seen_irq = flags;
    }
    return flags;
  }
  int16_t clearIrqStatus(uint16_t flags = RADIOLIB_SX126X_IRQ_ALL) override {
    const int16_t status = CustomSX1262::clearIrqStatus(flags);
    if (status == RADIOLIB_ERR_NONE) seen_irq &= ~static_cast<uint32_t>(flags);
    return status;
  }
  int16_t startReceive() override {
    observe_rx = false;
    seen_irq = 0;
    if (reference_mode) return DiagnosticRadio<CustomSX1262>::startReceive();
    const int16_t status = SX1262::startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF,
      RADIOLIB_IRQ_RX_DEFAULT_FLAGS | (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED) |
      (1UL << RADIOLIB_IRQ_SYNC_WORD_VALID), RADIOLIB_IRQ_RX_DEFAULT_MASK, 0);
    diagnostics.record(status, true);
    observe_rx = status == RADIOLIB_ERR_NONE;
    return status;
  }
};
class MonitorSX1262Wrapper : public CustomSX1262Wrapper {
 public:
  MonitorSX1262Wrapper(MonitorSX1262 &radio, mesh::MainBoard &board)
      : CustomSX1262Wrapper(radio, board), monitor_(radio) {}
  // Expose the inherited standby/state transition only on this test wrapper.
  using RadioLibWrapper::idle;
  using RadioLibWrapper::startRecv;
  bool rx_test_lock{false};
  bool startSendRaw(const uint8_t *data, int len) override {
    if (rx_test_lock) return false;
    monitor_.observe_rx = false;
    return CustomSX1262Wrapper::startSendRaw(data, len);
  }
 private:
  MonitorSX1262 &monitor_;
};
#endif

/// MeshCore::Mesh subclass. Surfaces interesting events to the owning
/// ESPHome component and answers channel-hash lookups from the dispatcher.
class EsphomeMesh : public mesh::Mesh {
  friend class MeshCoreComponent;
 public:
  EsphomeMesh(MeshCoreComponent *owner, mesh::Radio &radio, mesh::MillisecondClock &ms,
              mesh::RNG &rng, mesh::RTCClock &rtc, mesh::PacketManager &mgr,
              mesh::MeshTables &tables)
      : mesh::Mesh(radio, ms, rng, rtc, mgr, tables), owner_(owner) {}

 protected:
  void onAdvertRecv(mesh::Packet *packet, const mesh::Identity &id, uint32_t timestamp,
                    const uint8_t *app_data, size_t app_data_len) override;
  void onAnonDataRecv(mesh::Packet *packet, const uint8_t *secret, const mesh::Identity &sender,
                      uint8_t *data, size_t len) override;
  int searchChannelsByHash(const uint8_t *hash, mesh::GroupChannel channels[],
                           int max_matches) override;
  void onGroupDataRecv(mesh::Packet *packet, uint8_t type, const mesh::GroupChannel &channel,
                       uint8_t *data, size_t len) override;
  void onControlDataRecv(mesh::Packet *packet) override;
  void onTraceRecv(mesh::Packet *packet, uint32_t tag, uint32_t auth_code, uint8_t flags,
                   const uint8_t *path_snrs, const uint8_t *path_hashes,
                   uint8_t path_len) override;

  /// Whether to flood-forward packets we hear. Defaults to false (the
  /// upstream Mesh::allowPacketForward default — companion behaviour).
  /// In repeater role we let everything through; the dispatcher's
  /// dedup tables and path-length checks still keep the network sane.
  bool allowPacketForward(const mesh::Packet *packet) override;
  mesh::DispatcherAction onRecvPacket(mesh::Packet *packet) override;
  void logRxRaw(float snr, float rssi, const uint8_t raw[], int len) override;
  void logTx(mesh::Packet *packet, int len) override;
  void logTxFail(mesh::Packet *packet, int len) override;
  void log_forward_summary_();
  bool forward_log_slot_();
  void log_forward_tx_(mesh::Packet *packet, int len, bool success);
  uint32_t fwd_rx_{0}, fwd_dup_{0}, fwd_scheduled_{0}, fwd_release_{0};
  uint32_t fwd_flood_tx_{0}, fwd_flood_fail_{0}, fwd_other_tx_{0}, fwd_other_fail_{0};
  uint32_t fwd_log_window_ms_{0}, fwd_log_lines_{0}, fwd_log_suppressed_{0};
  float getAirtimeBudgetFactor() const override { return 19.0f; }

 private:
  int searchPeersByHash(const uint8_t *hash) override;
  void onAckRecv(mesh::Packet *packet, uint32_t ack_crc) override;
  int peer_matches_[4]{};
  int peer_match_count_{0};
  void getPeerSharedSecret(uint8_t *dest, int idx) override;
  void onPeerDataRecv(mesh::Packet *packet, uint8_t type, int idx, const uint8_t *secret, uint8_t *data, size_t len) override;
  bool onPeerPathRecv(mesh::Packet *packet, int idx, const uint8_t *secret, uint8_t *path, uint8_t path_len, uint8_t extra_type, uint8_t *extra, uint8_t extra_len) override;
  void reply_remote_(mesh::Packet *request, const mesh::Identity &peer, const uint8_t *secret, const uint8_t *data, size_t len);
  mesh::Identity remote_peer_;
  uint8_t remote_secret_[PUB_KEY_SIZE]{}, remote_path_[MAX_PATH_SIZE]{};
  uint8_t remote_path_len_{0xff};
  bool remote_active_{false};
  uint32_t remote_last_ts_{0}, remote_last_ms_{0}, remote_attempt_ms_{0};
  MeshCoreComponent *owner_;
};

/// Container for the meshcore text_sensor platform.
class MeshCoreTextSensor : public Component {
 public:
  void set_last_message(text_sensor::TextSensor *s) { this->last_message_ = s; }
  void set_neighbor_summary(text_sensor::TextSensor *s) { neighbor_summary_ = s; }
  void set_discovery_summary(text_sensor::TextSensor *s) { discovery_summary_ = s; }
  void set_radio_registers(text_sensor::TextSensor *s) { radio_registers_ = s; }
  void set_crash_summary(text_sensor::TextSensor *s) { crash_summary_ = s; }
  void publish_crash_summary(const std::string &v) { if (crash_summary_) crash_summary_->publish_state(v); }
  void publish_radio_registers(const std::string &v) { if (radio_registers_) radio_registers_->publish_state(v); }
  void publish_discovery_summary(const std::string &v) { if (discovery_summary_) discovery_summary_->publish_state(v); }
  void publish_neighbor_summary(const std::string &v) { if (neighbor_summary_) neighbor_summary_->publish_state(v); }
  void publish_last_message(const std::string &payload) {
    if (this->last_message_ != nullptr) {
      this->last_message_->publish_state(payload);
    }
  }

 protected:
  text_sensor::TextSensor *last_message_{nullptr};
  text_sensor::TextSensor *neighbor_summary_{nullptr};
  text_sensor::TextSensor *discovery_summary_{nullptr};
  text_sensor::TextSensor *radio_registers_{nullptr};
  text_sensor::TextSensor *crash_summary_{nullptr};
};

/// Bundle of optional numeric sensors exposed by the meshcore hub.
class MeshCoreSensorBundle : public Component {
 public:
  void set_rssi_sensor(sensor::Sensor *s) { this->rssi_ = s; }
  void set_radio_irq_preamble_sensor(sensor::Sensor *s) { radio_irq_preamble_ = s; }
  void publish_radio_irq_preamble(float v) { if (radio_irq_preamble_) radio_irq_preamble_->publish_state(v); }
  void set_radio_irq_sync_sensor(sensor::Sensor *s) { radio_irq_sync_ = s; }
  void publish_radio_irq_sync(float v) { if (radio_irq_sync_) radio_irq_sync_->publish_state(v); }
  void set_radio_irq_header_valid_sensor(sensor::Sensor *s) { radio_irq_header_valid_ = s; }
  void publish_radio_irq_header_valid(float v) { if (radio_irq_header_valid_) radio_irq_header_valid_->publish_state(v); }
  void set_radio_irq_header_error_sensor(sensor::Sensor *s) { radio_irq_header_error_ = s; }
  void publish_radio_irq_header_error(float v) { if (radio_irq_header_error_) radio_irq_header_error_->publish_state(v); }
  void set_radio_irq_crc_error_sensor(sensor::Sensor *s) { radio_irq_crc_error_ = s; }
  void publish_radio_irq_crc_error(float v) { if (radio_irq_crc_error_) radio_irq_crc_error_->publish_state(v); }
  void set_radio_irq_rx_done_sensor(sensor::Sensor *s) { radio_irq_rx_done_ = s; }
  void publish_radio_irq_rx_done(float v) { if (radio_irq_rx_done_) radio_irq_rx_done_->publish_state(v); }
  void set_radio_current_rssi_sensor(sensor::Sensor *s) { radio_current_rssi_ = s; }
  void publish_radio_current_rssi(float v) { if (radio_current_rssi_) radio_current_rssi_->publish_state(v); }
  void set_radio_peak_rssi_sensor(sensor::Sensor *s) { radio_peak_rssi_ = s; }
  void publish_radio_peak_rssi(float v) { if (radio_peak_rssi_) radio_peak_rssi_->publish_state(v); }
  void set_discovery_results_sensor(sensor::Sensor *s) { discovery_results_ = s; }
  void publish_discovery_results(float v) { if (discovery_results_) discovery_results_->publish_state(v); }
  void set_rx_adverts_sensor(sensor::Sensor *s) { rx_adverts_ = s; }
  void publish_rx_adverts(float v) { if (rx_adverts_) rx_adverts_->publish_state(v); }
  void set_rx_channel_messages_sensor(sensor::Sensor *s) { rx_channel_messages_ = s; }
  void publish_rx_channel_messages(float v) { if (rx_channel_messages_) rx_channel_messages_->publish_state(v); }
  void set_rx_direct_messages_sensor(sensor::Sensor *s) { rx_direct_messages_ = s; }
  void publish_rx_direct_messages(float v) { if (rx_direct_messages_) rx_direct_messages_->publish_state(v); }
  void set_tx_zero_hop_adverts_queued_sensor(sensor::Sensor *s) { tx_zero_hop_adverts_queued_ = s; }
  void publish_tx_zero_hop_adverts_queued(float v) { if (tx_zero_hop_adverts_queued_) tx_zero_hop_adverts_queued_->publish_state(v); }
  void set_tx_flood_adverts_queued_sensor(sensor::Sensor *s) { tx_flood_adverts_queued_ = s; }
  void publish_tx_flood_adverts_queued(float v) { if (tx_flood_adverts_queued_) tx_flood_adverts_queued_->publish_state(v); }
  void set_radio_rx_packets_sensor(sensor::Sensor *s) { radio_rx_packets_ = s; }
  void publish_radio_rx_packets(float v) { if (radio_rx_packets_) radio_rx_packets_->publish_state(v); }
  void set_radio_rx_errors_sensor(sensor::Sensor *s) { radio_rx_errors_ = s; }
  void publish_radio_rx_errors(float v) { if (radio_rx_errors_) radio_rx_errors_->publish_state(v); }
  void set_radio_crc_errors_sensor(sensor::Sensor *s) { radio_crc_errors_ = s; }
  void publish_radio_crc_errors(float v) { if (radio_crc_errors_) radio_crc_errors_->publish_state(v); }
  void set_radio_header_errors_sensor(sensor::Sensor *s) { radio_header_errors_ = s; }
  void publish_radio_header_errors(float v) { if (radio_header_errors_) radio_header_errors_->publish_state(v); }
  void set_radio_spi_errors_sensor(sensor::Sensor *s) { radio_spi_errors_ = s; }
  void publish_radio_spi_errors(float v) { if (radio_spi_errors_) radio_spi_errors_->publish_state(v); }
  void set_radio_other_errors_sensor(sensor::Sensor *s) { radio_other_errors_ = s; }
  void publish_radio_other_errors(float v) { if (radio_other_errors_) radio_other_errors_->publish_state(v); }
  void set_radio_rx_start_errors_sensor(sensor::Sensor *s) { radio_rx_start_errors_ = s; }
  void publish_radio_rx_start_errors(float v) { if (radio_rx_start_errors_) radio_rx_start_errors_->publish_state(v); }
  void set_radio_last_error_sensor(sensor::Sensor *s) { radio_last_error_ = s; }
  void publish_radio_last_error(float v) { if (radio_last_error_) radio_last_error_->publish_state(v); }
  void set_radio_last_error_uptime_sensor(sensor::Sensor *s) { radio_last_error_uptime_ = s; }
  void publish_radio_last_error_uptime(float v) { if (radio_last_error_uptime_) radio_last_error_uptime_->publish_state(v); }
  void set_rx_packets_sensor(sensor::Sensor *s) { rx_packets_ = s; }
  void publish_rx_packets(float v) { if (rx_packets_ != nullptr) rx_packets_->publish_state(v); }
  void set_tx_packets_sensor(sensor::Sensor *s) { tx_packets_ = s; }
  void publish_tx_packets(float v) { if (tx_packets_ != nullptr) tx_packets_->publish_state(v); }
  void set_forward_allowed_sensor(sensor::Sensor *s) { forward_allowed_ = s; }
  void publish_forward_allowed(float v) { if (forward_allowed_ != nullptr) forward_allowed_->publish_state(v); }
  void set_forward_denied_sensor(sensor::Sensor *s) { forward_denied_ = s; }
  void publish_forward_denied(float v) { if (forward_denied_ != nullptr) forward_denied_->publish_state(v); }
  void set_tx_airtime_sensor(sensor::Sensor *s) { tx_airtime_ = s; }
  void publish_tx_airtime(float v) { if (tx_airtime_ != nullptr) tx_airtime_->publish_state(v); }
  void set_rx_airtime_sensor(sensor::Sensor *s) { rx_airtime_ = s; }
  void publish_rx_airtime(float v) { if (rx_airtime_ != nullptr) rx_airtime_->publish_state(v); }
  void set_noise_floor_sensor(sensor::Sensor *s) { noise_floor_ = s; }
  void publish_noise_floor(float v) { if (noise_floor_ != nullptr) noise_floor_->publish_state(v); }
  void set_neighbors_sensor(sensor::Sensor *s) { neighbors_ = s; }
  void publish_neighbors(float v) { if (neighbors_ != nullptr) neighbors_->publish_state(v); }
  void set_tx_duty_cycle_sensor(sensor::Sensor *s) { tx_duty_cycle_ = s; }
  void publish_tx_duty_cycle(float v) { if (tx_duty_cycle_ != nullptr) tx_duty_cycle_->publish_state(v); }
  void set_snr_sensor(sensor::Sensor *s) { this->snr_ = s; }
  void set_battery_sensor(sensor::Sensor *s) { this->battery_ = s; }

  void publish_rssi(float dbm) {
    if (this->rssi_ != nullptr) this->rssi_->publish_state(dbm);
  }
  void publish_snr(float db) {
    if (this->snr_ != nullptr) this->snr_->publish_state(db);
  }
  void publish_battery_voltage(float volts) {
    if (this->battery_ != nullptr) this->battery_->publish_state(volts);
  }

 protected:
  sensor::Sensor *rssi_{nullptr};
  sensor::Sensor *radio_irq_preamble_{nullptr};
  sensor::Sensor *radio_irq_sync_{nullptr};
  sensor::Sensor *radio_irq_header_valid_{nullptr};
  sensor::Sensor *radio_irq_header_error_{nullptr};
  sensor::Sensor *radio_irq_crc_error_{nullptr};
  sensor::Sensor *radio_irq_rx_done_{nullptr};
  sensor::Sensor *radio_current_rssi_{nullptr};
  sensor::Sensor *radio_peak_rssi_{nullptr};
  sensor::Sensor *discovery_results_{nullptr};
  sensor::Sensor *rx_packets_{nullptr};
  sensor::Sensor *rx_adverts_{nullptr};
  sensor::Sensor *rx_channel_messages_{nullptr};
  sensor::Sensor *rx_direct_messages_{nullptr};
  sensor::Sensor *tx_zero_hop_adverts_queued_{nullptr};
  sensor::Sensor *tx_flood_adverts_queued_{nullptr};
  sensor::Sensor *radio_rx_packets_{nullptr};
  sensor::Sensor *radio_rx_errors_{nullptr};
  sensor::Sensor *radio_crc_errors_{nullptr};
  sensor::Sensor *radio_header_errors_{nullptr};
  sensor::Sensor *radio_spi_errors_{nullptr};
  sensor::Sensor *radio_other_errors_{nullptr};
  sensor::Sensor *radio_rx_start_errors_{nullptr};
  sensor::Sensor *radio_last_error_{nullptr};
  sensor::Sensor *radio_last_error_uptime_{nullptr};
  sensor::Sensor *tx_packets_{nullptr};
  sensor::Sensor *forward_allowed_{nullptr};
  sensor::Sensor *forward_denied_{nullptr};
  sensor::Sensor *tx_airtime_{nullptr};
  sensor::Sensor *rx_airtime_{nullptr};
  sensor::Sensor *noise_floor_{nullptr};
  sensor::Sensor *neighbors_{nullptr};
  sensor::Sensor *tx_duty_cycle_{nullptr};
  sensor::Sensor *snr_{nullptr};
  sensor::Sensor *battery_{nullptr};
};

/// Hub component: owns the MeshCore stack on the device.
class MeshCoreComponent : public Component {
  friend class EsphomeMesh;
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  // After WiFi so logger output during setup() reaches the dashboard.
  // The mesh stack itself is independent of WiFi.
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void set_node_name(const std::string &name) { this->node_name_ = name; }
#ifdef USE_MESHCORE_OBSERVER
  void set_mqtt_observer(const std::string &iata, const std::string &host, bool own_adverts) { observer_.configure(iata, host, own_adverts); }
#endif
  void set_storage_id(const std::string &id) { this->storage_id_ = id; }
  const std::string &storage_id() const { return storage_id_.empty() ? node_name_ : storage_id_; }
  void set_tcp_companion(const std::string &client, uint16_t port) { tcp_allowed_client_ = client; tcp_port_ = port; }
  void set_contact_cache_only(bool enabled) { contact_cache_only_ = enabled; }
  void set_tcp_channel_edits(bool enabled) { tcp_channel_edits_ = enabled; }
  void set_tcp_persist_messages(bool enabled) { tcp_persist_messages_ = enabled; }
  void set_telemetry_temperature(sensor::Sensor *s) { telemetry_temperature_ = s; }
  void set_telemetry_humidity(sensor::Sensor *s) { telemetry_humidity_ = s; }
  void set_telemetry_pressure(sensor::Sensor *s) { telemetry_pressure_ = s; }
  void queue_tcp_chat(const std::string &channel, const std::string &payload, uint32_t timestamp, int8_t snr, uint8_t path);
  void on_shutdown() override;
  void set_remote_password(const std::string &password) { remote_password_ = password; }
  const std::string &remote_password() const { return remote_password_; }
  bool accept_remote_login_timestamp(uint32_t ts);
  uint16_t remote_battery() { return board_.getBattMilliVolts(); }
  const std::string &node_name() const { return temporary_name_.empty() ? node_name_ : temporary_name_; }
  void set_allow_temporary_name(bool enabled) { allow_temporary_name_ = enabled; }
  bool remote_enabled() const { return repeater_ && !remote_password_.empty(); }
  void set_static_identity(const std::string &hex) { this->static_identity_hex_ = hex; }
  void set_repeater(bool repeater) { this->repeater_ = repeater; }
  void set_flood_limits(uint8_t all, uint8_t unscoped, uint8_t advert) { flood_max_ = all; flood_max_unscoped_ = unscoped; flood_max_advert_ = advert; }
  void add_region(const std::string &name);
  void set_channel_scope(const std::string &channel, const std::string &scope);
  bool allow_forward(const mesh::Packet *packet);
  void set_forwarding_enabled(bool enabled) { forwarding_enabled_ = enabled; }
  bool forwarding_enabled() const { return repeater_ && forwarding_enabled_; }
  void note_neighbor(const mesh::Identity &id, const char *name, float rssi, float snr, bool from_discovery = false);
  bool discover_repeaters();
  void publish_stats_();
  uint32_t forward_allowed() const { return forward_allowed_; }
  uint32_t forward_denied() const { return forward_denied_; }
   void set_gps_location(float latitude, float longitude) {
     this->gps_lat_ = latitude;
     this->gps_lng_ = longitude;
     this->gps_valid_ = !(std::isnan(latitude) || std::isnan(longitude));
   }
   void set_firmware_version(const std::string &version) { this->firmware_version_ = version; }
   void set_path_hash_mode(int mode) { this->path_hash_mode_ = mode; } // legacy metadata
   void set_path_hash_size(uint8_t size) { if (size >= 1 && size <= 3) this->path_hash_size_ = size; }
   void set_owner_name(const std::string &name) { this->owner_name_ = name; }
   void set_owner_serial(const std::string &serial) { this->owner_serial_ = serial; }
   void set_owner_model(const std::string &model) { this->owner_model_ = model; }
   bool is_repeater() const { return this->repeater_; }
   void set_zero_hop_advert_interval(uint32_t seconds) { zero_hop_advert_interval_sec_ = seconds; }
   void set_flood_advert_interval(uint32_t seconds) { flood_advert_interval_sec_ = seconds; }
   void set_neighbor_timeout(uint32_t seconds) { neighbor_timeout_ms_ = seconds * 1000U; }

  void set_last_message_sensor(MeshCoreTextSensor *s) { this->last_message_sensor_ = s; }
  void set_sensor_bundle(MeshCoreSensorBundle *b) { this->sensors_ = b; }

  /// Register a group channel from YAML. Called once per `channels:` entry
  /// during codegen. `psk_base64` must decode to 16 or 32 bytes.
  void add_channel(const std::string &name, const std::string &psk_base64);

  /// Send `text` on the first configured channel. Returns false if the
  /// mesh isn't ready or no channels are configured.
  bool send_text_message(const std::string &text);

  /// Public wrapper called from YAML actions to trigger a manual self-advert.
  void send_self_advert() { this->send_self_advert_(); }
  // Explicit manual tests; normal scheduled advertisements remain unchanged.
  bool test_advert(bool flood, const std::string &scope = "");
  // SX1262 test mode is RAM-only, expires after 10 minutes, no RF retuning.
  bool request_radio_reference(bool enabled);
  bool radio_reference_active() const { return reference_active_; }
  // RX-only test, never persists or retunes while the dispatcher is active.
  bool request_rf_test(int sf, int offset_khz, bool boost, bool sweep = false);
  bool request_rf_switch_ab_test();
  void stop_rf_test();
  bool rf_test_active() const { return rf_active_; }
  std::string rf_test_summary() const { return rf_summary_; }

  /// Send `text` on the channel matching `channel_name`. Returns false
  /// if the mesh isn't ready, the channel name is not in the configured
  /// list, or the underlying flood fails.
  bool send_text_message(const std::string &channel_name, const std::string &text, uint32_t timestamp = 0, const TransportKey *override_scope = nullptr);

  /// Adopt `mesh_timestamp` (UNIX epoch seconds, from a received packet)
  /// as our local RTC if it looks more accurate than what we have. The
  /// guard is two-sided: we only accept timestamps that are (a) past
  /// our hard "real world" floor of 1 Jan 2024, and (b) at least
  /// MIN_MESH_TIME_BUMP_SEC newer than the current local time, which
  /// keeps small jitter from constantly re-writing NVS.
  void bump_rtc_from_mesh(uint32_t mesh_timestamp);
  void set_build_epoch(uint32_t ts) { build_epoch_ = ts; }
#ifdef USE_TIME
  void set_time_source(time::RealTimeClock *source) { time_source_ = source; }
#endif
  void on_message_received(const std::string &channel, const std::string &payload, float rssi, float snr);
  const std::vector<ChannelDetails> &channels() const { return this->channels_; }

  void add_on_message_callback(std::function<void(const std::string &, const std::string &, float, float)> &&callback) {
    this->message_callback_.add(std::move(callback));
  }

 protected:
  void start_mesh_();
  void poll_radio_monitor_();
  void update_radio_reference_();
  bool service_rf_test_();
#if defined(USE_SX1262)
  bool apply_rf_test_profile_(int sf, int offset_khz, bool boost, bool alternate_switch = false);
  void finish_rf_test_step_();
  void start_rf_test_step_();
  void restore_rf_test_();
#endif
  bool rf_requested_{false}, rf_active_{false}, rf_restore_{false}, rf_sweep_{false};
  bool rf_boost_{true}, rf_original_boost_{false};
  bool rf_switch_ab_{false};
  int rf_rxen_level_{-1}, rf_txen_level_{-1};
  int rf_sf_{8}, rf_offset_{0}, rf_step_{0};
  uint32_t rf_requested_ms_{0}, rf_step_ms_{0}, rf_restore_ms_{0};
  uint32_t rf_rx_base_{0}, rf_errors_base_{0}, rf_irq_base_[6]{};
  float rf_best_rssi_{NAN}, rf_best_snr_{NAN};
  std::string rf_summary_{"Idle"};
  std::string rf_results_;
  bool reference_requested_{false}, reference_active_{false};
  uint32_t reference_started_ms_{0};
  void publish_radio_registers_();
  uint32_t monitor_irq_ms_{0}, monitor_rssi_ms_{0}, monitor_publish_ms_{0};
  float monitor_rssi_{NAN}, monitor_peak_{NAN};
  uint32_t startup_ms_{0};
  bool startup_pending_{false};
  bool load_or_create_identity_();
  void on_battery_sample_();
  bool send_self_advert_(bool flood = true, const TransportKey *scope = nullptr);
  void tcp_loop_();
  void tcp_close_client_();
  void tcp_close_();
  bool tcp_frame_(const uint8_t *data, size_t len);
  void tcp_command_(const uint8_t *data, size_t len);
  size_t tcp_slot_count_() const;
  void tcp_load_channels_();
  struct TcpContact {
    uint8_t key[32]{};
    uint8_t type{0}, flags{0}, path_len{0xff};
    uint8_t path[MAX_PATH_SIZE]{};
    char name[32]{};
    uint32_t advert_ts{0}, lastmod{0};
    int32_t lat{0}, lon{0};
  };
  static constexpr size_t TCP_CONTACT_LIMIT = 256;
  contact_safety::Table<TcpContact, TCP_CONTACT_LIMIT> tcp_contacts_;
  bool contact_cache_only_{false};
  struct StoredContacts { uint32_t version, count; TcpContact contacts[32]; }; // legacy only
  struct ContactPrefs { uint8_t version{1}, manual{1}, flags{0x1f}, max_hops{0}; };
  ContactPrefs contact_prefs_;
  ESPPreferenceObject contact_prefs_store_;
  bool tcp_save_contact_prefs_();
  bool tcp_contact_room_();
  contact_safety::Table<uint16_t, TCP_CONTACT_LIMIT> tcp_contact_sync_;
  size_t tcp_contact_sync_pos_{0};
  uint32_t tcp_contact_sync_latest_{0};
  bool tcp_contact_sync_active_{false};
  void tcp_pump_contacts_();
  bool tcp_contacts_dirty_{false};
  uint32_t tcp_contacts_dirty_ms_{0};
  bool tcp_load_contacts_();
  void tcp_save_contacts_();
  void tcp_contacts_changed_();
  int tcp_find_contact_(const uint8_t *key, size_t len) const;
  void tcp_contact_frame_(uint8_t code, const TcpContact &contact);
  void tcp_note_contact_(const mesh::Identity &id, uint8_t type, const char *name, uint32_t ts, int32_t lat, int32_t lon, uint8_t hops);
  struct TcpAdvertPath { uint8_t key[32]{}, path[MAX_PATH_SIZE]{}, path_len{0}; uint32_t received{0}, seen_ms{0}; };
  contact_safety::Table<TcpAdvertPath, TCP_CONTACT_LIMIT> tcp_advert_paths_;
  void tcp_note_advert_path_(const mesh::Identity &id, const mesh::Packet *packet);
  struct PendingGuest { uint8_t key[32]{}; uint32_t tag{0}, started{0}; };
  std::vector<PendingGuest> tcp_guests_;
  uint32_t tcp_guest_last_send_{0}, guest_reply_ms_{0};
  bool tcp_guest_response_(const uint8_t *key, uint8_t type, const uint8_t *data, size_t len);
  void tcp_peer_data_(mesh::Packet *packet, int index, const uint8_t *secret, uint8_t type, const uint8_t *data, size_t len);
  bool tcp_peer_path_(mesh::Packet *packet, int index, const uint8_t *secret, uint8_t *path, uint8_t path_len, uint8_t extra_type, uint8_t *extra, size_t extra_len);
  void tcp_ack_(mesh::Packet *packet, uint32_t ack);
  void tcp_sent_(uint32_t tag, uint32_t timeout, bool flood);
  void tcp_send_peer_packet_(mesh::Packet *packet, const TcpContact &contact);
  struct PendingAck { uint32_t tag{0}, started{0}; };
  PendingAck tcp_acks_[8]{};
  uint8_t tcp_ack_next_{0};
  struct PendingRemote { uint8_t key[32]{}; uint8_t command{0}; uint32_t tag{0}, started{0}; };
  PendingRemote tcp_remote_{};
  struct TcpDirect { uint8_t key[32]{}; uint8_t path{0xff}, type{0}; int8_t snr{0}; uint32_t timestamp{0}; std::string text; };
  std::vector<TcpDirect> tcp_direct_inbox_;
  void tcp_rebuild_channels_();
  bool tcp_save_channel_(size_t slot, const std::string &name, const uint8_t *key);
  size_t tcp_yaml_channels_{0};
  bool tcp_channel_edits_{true};
  struct StoredChannel { uint32_t version; char name[32]; uint8_t key[16]; };
  StoredChannel tcp_dynamic_[16]{};
  const ChannelDetails *tcp_channel_at_(size_t slot) const;
  int tcp_slot_for_(const std::string &name) const;
  std::string tcp_allowed_client_;
  uint16_t tcp_port_{5000};
  int tcp_server_{-1}, tcp_client_{-1};
  bool tcp_started_{false};
  bool tcp_raw_reported_{false}, tcp_raw_drop_reported_{false};
  uint8_t tcp_app_version_{3};
  uint32_t tcp_retry_ms_{0}, tcp_last_io_{0}, tcp_last_send_{0};
  std::vector<uint8_t> tcp_rx_;
  static constexpr size_t TCP_TX_LIMIT = 8192;
  std::unique_ptr<uint8_t[]> tcp_tx_;
  size_t tcp_tx_size_{0};
  struct TcpChat { uint8_t channel, path; int8_t snr; uint32_t timestamp; std::string text; };
  std::vector<TcpChat> tcp_inbox_;
  bool tcp_persist_messages_{false}, tcp_messages_dirty_{false};
  uint32_t tcp_messages_dirty_ms_{0};
  static constexpr size_t TCP_INBOX_LIMIT = 128;
  bool tcp_messages_retry_{false};
  bool tcp_inbox_make_room_(bool direct);
  struct StoredMessage { uint8_t direct, channel, path, type; int8_t snr; uint8_t identity[32]; uint32_t timestamp; char text[161]; };
  struct StoredMessages { uint32_t version, count; StoredMessage messages[16]; }; // legacy v2 snapshot, migration only
  void tcp_restore_message_(const StoredMessage &m);
  void tcp_messages_changed_();
  void tcp_load_messages_();
  void tcp_save_messages_();
  void tcp_channel_fingerprint_(const ChannelDetails &ch, uint8_t *dest) const;
  size_t make_telemetry_(uint8_t *out, size_t cap);
  sensor::Sensor *telemetry_temperature_{nullptr}, *telemetry_humidity_{nullptr}, *telemetry_pressure_{nullptr};

   std::string node_name_{"esphome-mesh"};
   // RAM-only display alias, never used as NVS/identity storage namespace.
   std::string temporary_name_;
   bool allow_temporary_name_{false}, restore_advert_pending_{false};
   uint32_t temporary_name_started_{0};
   // Stable namespace for all existing MeshCore preferences; empty preserves legacy behaviour.
   std::string storage_id_;
   bool repeater_{false};
   uint8_t flood_max_{16}, flood_max_unscoped_{5}, flood_max_advert_{5};
   std::vector<TransportKey> region_keys_;
   struct ChannelScope { std::string name; TransportKey key; };
   std::vector<ChannelScope> channel_scopes_;
   TransportKey tcp_scope_{};
   TransportKey tcp_default_scope_{};
   std::string tcp_default_scope_name_;
   std::vector<std::string> region_names_;
   bool tcp_unscoped_{false};
   const TransportKey *tcp_effective_scope_() const;
   uint32_t forward_allowed_{0}, forward_denied_{0};
   // Last policy decision within the synchronous Mesh::onRecvPacket call.
   const char *forward_policy_reason_{"not-evaluated"};
   const char *forward_policy_scope_{"unknown"};
   uint32_t forward_denial_counts_[5]{}; // disabled, hop limit, invalid path, loop, region
   bool forwarding_enabled_{true};
   struct Neighbor { uint8_t key[32]; uint32_t seen; char name[32]; int16_t rssi; int8_t snr; bool discovery_only; };
   struct DiscoveryResult { uint8_t key[32]; uint8_t key_len, type; int16_t rssi; int8_t local_snr, remote_snr; };
   std::vector<DiscoveryResult> discovery_results_;
   bool discovery_active_{false}, discovery_started_{false}, discovery_from_app_{false}, discovery_replied_{false};
   uint32_t discovery_started_ms_{0}, discovery_reply_ms_{0}, discovery_tag_{0}, discovery_mod_ts_{0};
   uint8_t discovery_filter_{0};
   bool start_discovery_(const uint8_t *payload, size_t len, bool from_app);
   void receive_control_(mesh::Packet *packet);
   void publish_discovery_();
   std::vector<Neighbor> neighbors_;
   uint32_t last_stats_ms_{0}, last_tx_airtime_{0}, stats_start_ms_{0};
   uint32_t zero_hop_advert_interval_sec_{14400}, flood_advert_interval_sec_{172800};
   uint32_t neighbor_timeout_ms_{259200000U};
   uint32_t last_zero_hop_advert_ms_{0}, last_flood_advert_ms_{0};
   uint32_t zero_hop_retry_ms_{0}, flood_retry_ms_{0};
   bool zero_hop_retry_pending_{false}, flood_retry_pending_{false};
   uint32_t rx_adverts_{0}, rx_channel_messages_{0}, rx_direct_messages_{0};
   uint32_t tx_zero_hop_adverts_queued_{0}, tx_flood_adverts_queued_{0};
  // Optional hex-encoded static identity from YAML. When non-empty,
  // wins over whatever's cached in NVS.
  std::string static_identity_hex_;
  std::string remote_password_;
#ifdef USE_MESHCORE_OBSERVER
  Observer observer_;
  bool observer_stats_sampled_{false}, observer_boot_advert_{false};
  uint32_t observer_stats_ms_{0};
#endif
  ESPPreferenceObject remote_login_pref_;
  uint32_t remote_login_highwater_{0};

  MeshCoreTextSensor *last_message_sensor_{nullptr};
  MeshCoreSensorBundle *sensors_{nullptr};
  CallbackManager<void(const std::string &, const std::string &, float, float)> message_callback_;

  // Pending channel configs supplied during codegen. These are decoded
  // into channels_ during setup() once MeshCore globals are available.
  struct PendingChannel {
    std::string name;
    std::string psk_base64;
  };
  std::vector<PendingChannel> pending_channels_;
  std::vector<ChannelDetails> channels_;

  // MeshCore stack components. Heap-allocated for ones whose constructors
  // need values not available at component construction time.
  ESP32Board board_;
  StationRTCClock rtc_clock_;
  uint32_t build_epoch_{1715770351U}, last_time_save_{0}, last_clock_poll_ms_{0};
  bool trusted_clock_{false}, clock_from_source_{false};
  void sync_trusted_clock_(uint32_t ts, bool from_source);
  void poll_clock_();
#ifdef USE_TIME
  time::RealTimeClock *time_source_{nullptr};
#endif
  ArduinoMillis ms_clock_;
  StdRNG rng_;
  SimpleMeshTables tables_;

  // Concrete radio type chosen at compile time from the YAML radio:
  // selector. RadioLibWrapper is the common base both wrappers share.
#if defined(USE_SX1262)
  using ConcreteRadio = MonitorSX1262;
  using ConcreteRadioWrapper = MonitorSX1262Wrapper;
#elif defined(USE_SX1276)
  using ConcreteRadio = DiagnosticRadio<CustomSX1276>;
  using ConcreteRadioWrapper = CustomSX1276Wrapper;
#endif

  std::unique_ptr<ConcreteRadio> radio_;
  std::unique_ptr<ConcreteRadioWrapper> radio_wrapper_;
  std::unique_ptr<StaticPoolPacketManager> packet_mgr_;
   std::unique_ptr<EsphomeMesh> mesh_;

   bool ready_{false};
   bool mesh_time_synced_{false};
   uint32_t last_battery_pub_ms_{0};

  // Preference handle for the persisted identity blob (prv_key + pub_key).
  ESPPreferenceObject identity_pref_;
  // Preference handle for the highest mesh-learned timestamp we've
  // adopted into our RTC. Persisted so the next boot doesn't fall back
  // to MeshCore's hard-coded May 2024 baseline.
  ESPPreferenceObject mesh_time_pref_;

   // GPS location for self-adverts. NaN means no GPS.
   float gps_lat_{std::nanf("")};
   float gps_lng_{std::nanf("")};
   bool gps_valid_{false};

   // firmware_version and path_hash_mode. Defaults are applied during
   // setup() if the YAML didn't provide them.
   std::string firmware_version_{};
   int path_hash_mode_{2};  // legacy metadata, not a wire path width
   uint8_t path_hash_size_{1}; // set by YAML codegen; repeater default is 2

   // owner.info
   std::string owner_name_{};
   std::string owner_serial_{};
   std::string owner_model_{};
 };

}  // namespace meshcore
}  // namespace esphome
