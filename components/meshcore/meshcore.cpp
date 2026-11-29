#include "meshcore.h"
#include <target.h>

#include <base64.hpp>

#include "esphome/core/log.h"
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif

#include <Utils.h>
#include <helpers/AdvertDataHelpers.h>
#include <helpers/RoutingPolicy.h>
#include <SHA256.h>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore";

// Pool of packet buffers shared by the mesh stack.  Increased from the
// default 16 to accommodate higher traffic loads (periodic self-adverts,
// table updates, concurrent group messages).  Adjust if RAM is constrained.
// Each mesh::Packet is ~256 bytes; 96 slots costs ~24 KB of heap.
static constexpr int PACKET_POOL_SIZE = 96;

// Max text body for a group message, matching BaseChatMesh's MAX_TEXT_LEN
// (10 * CIPHER_BLOCK_SIZE = 160). Defined locally so we don't have to
// pull in all of BaseChatMesh.h just for one constant.
static constexpr size_t MESHCORE_MAX_TEXT_LEN = 10 * CIPHER_BLOCK_SIZE;

// "Real world" floor for accepting mesh-learned timestamps: 2024-01-01
// 00:00:00 UTC. Stops a misbehaving / freshly-booted peer from
// fast-forwarding our clock to junk values. MeshCore's own RTC bootstrap
// uses 2024-05-15 (1715770351); we go a few months earlier so our
// floor always trails the upstream baseline by a comfortable margin.
static constexpr uint32_t MESH_TIME_FLOOR = 1704067200U;

// Minimum delta in seconds between the incoming timestamp and the
// current RTC before we bother bumping. Keeps small jitter from
// constantly re-writing NVS as adverts arrive.
static constexpr uint32_t MIN_MESH_TIME_BUMP_SEC = 60;

// ---- MeshCoreComponent ----

void MeshCoreComponent::setup() {
  this->startup_ms_ = millis();
#ifdef USE_WIFI
  if (wifi::global_wifi_component != nullptr) {
    this->startup_pending_ = true;
    ESP_LOGI(TAG, "Waiting for WiFi/IP before radio initialization (timeout 120s)");
    return;
  }
#endif
  this->start_mesh_();
}

void MeshCoreComponent::start_mesh_() {
  ESP_LOGCONFIG(TAG, "Setting up MeshCore hub '%s'...", this->node_name_.c_str());

  this->board_.begin();
  this->rtc_clock_.begin();

  // Construct the concrete radio. The Module(...) constructor takes
  // different signal pins for the two families:
  //   SX126x: NSS, DIO1, RESET, BUSY (BUSY is the SX126x-specific
  //           "modem busy" pin)
  //   SX127x: NSS, DIO0, RESET, DIO1 (DIO0 = packet-done IRQ; no
  //           BUSY pin on this family). DIO1 is optional on SX127x;
  //           pass RADIOLIB_NC when omitted so RadioLib polls.
#if defined(USE_SX1262)
  this->radio_ = std::unique_ptr<ConcreteRadio>(
      new ConcreteRadio(new Module(P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY)));
#elif defined(USE_SX1276)
  this->radio_ = std::unique_ptr<ConcreteRadio>(
      new ConcreteRadio(new Module(P_LORA_NSS, P_LORA_DIO_0, P_LORA_RESET, P_LORA_DIO_1)));
#endif

  // Rather than calling MeshCore's std_init() (which logs to Serial
  // and returns just a bool), drive RadioLib's begin() directly so
  // any failure surfaces with a numeric error code in the ESPHome log.
  // The parameters mirror upstream's CustomSX1262/SX1276::std_init
  // helpers so behaviour is the same on success.
  SPI.begin(P_LORA_SCLK, P_LORA_MISO, P_LORA_MOSI);

  // Match upstream v1.16.0 preamble logic: longer preamble at lower
  // spreading factors improves packet detection reliability.
  const int preamble = (LORA_SF <= 8) ? 32 : 16;

#if defined(USE_SX1262)
#if defined(ESPHOME_MESHCORE_RXEN) && defined(ESPHOME_MESHCORE_TXEN)
  // RadioLib drives both pins low in idle and selects one during RX/TX.
  pinMode(ESPHOME_MESHCORE_RXEN, OUTPUT);
  pinMode(ESPHOME_MESHCORE_TXEN, OUTPUT);
  digitalWrite(ESPHOME_MESHCORE_RXEN, LOW);
  digitalWrite(ESPHOME_MESHCORE_TXEN, LOW);
#endif
  float tcxo = SX126X_DIO3_TCXO_VOLTAGE;
  int16_t status = this->radio_->begin(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR,
                                       RADIOLIB_SX126X_SYNC_WORD_PRIVATE,
                                       LORA_TX_POWER, preamble, tcxo);
  if (status == RADIOLIB_ERR_SPI_CMD_FAILED || status == RADIOLIB_ERR_SPI_CMD_INVALID) {
    // Common on boards without a TCXO: retry with the XOSC (0V) path.
    ESP_LOGW(TAG, "radio init: TCXO failed (status=%d), retrying with XOSC", status);
    status = this->radio_->begin(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR,
                                 RADIOLIB_SX126X_SYNC_WORD_PRIVATE,
                                 LORA_TX_POWER, preamble, 0.0f);
  }
#elif defined(USE_SX1276)
  int16_t status = this->radio_->begin(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR,
                                       RADIOLIB_SX126X_SYNC_WORD_PRIVATE,
                                       LORA_TX_POWER, preamble);
#endif

  if (status != RADIOLIB_ERR_NONE) {
    ESP_LOGE(TAG, "radio init failed (RadioLib status=%d); mesh stack will stay disabled",
             (int) status);
    ESP_LOGE(TAG, "  RadioLib error code reference (sx126x/sx127x):");
    ESP_LOGE(TAG, "    -2:   chip not found (radio not responding to SPI)");
    ESP_LOGE(TAG, "    -8:   invalid bandwidth for this chip");
    ESP_LOGE(TAG, "    -9:   invalid spreading factor for this chip");
    ESP_LOGE(TAG, "    -10:  invalid coding rate for this chip");
    ESP_LOGE(TAG, "    -12:  invalid frequency for this chip");
    ESP_LOGE(TAG, "    -13:  invalid output power (try lowering tx_power; SX1276");
    ESP_LOGE(TAG, "          PA_BOOST tops out around +17 dBm with default config)");
    ESP_LOGE(TAG, "    -707: SPI cmd failed (TCXO mismatch on SX126x)");
    ESP_LOGE(TAG, "  Common causes: wrong SPI/DIO/RST pins; radio LDO unpowered;");
    ESP_LOGE(TAG, "  dio1_pin set on a board that doesn't wire DIO1 (try omitting).");
    this->mark_failed();
    return;
  }

  // CRC + any radio-family-specific tunings that std_init applied.
  this->radio_->setCRC(1);
#if defined(USE_SX1262)
#if defined(ESPHOME_MESHCORE_RXEN) && defined(ESPHOME_MESHCORE_TXEN)
  this->radio_->setDio2AsRfSwitch(false);
#if ESPHOME_MESHCORE_RF_SWAP
  this->radio_->setRfSwitchPins(ESPHOME_MESHCORE_TXEN, ESPHOME_MESHCORE_RXEN);
#else
  this->radio_->setRfSwitchPins(ESPHOME_MESHCORE_RXEN, ESPHOME_MESHCORE_TXEN);
#endif
  ESP_LOGCONFIG(TAG, "External RF switch: RXEN=%d TXEN=%d swapped=%d",
                ESPHOME_MESHCORE_RXEN, ESPHOME_MESHCORE_TXEN, ESPHOME_MESHCORE_RF_SWAP);
#elif defined(SX126X_DIO2_AS_RF_SWITCH)
  this->radio_->setDio2AsRfSwitch(SX126X_DIO2_AS_RF_SWITCH);
#endif
#ifdef SX126X_RX_BOOSTED_GAIN
  this->radio_->setRxBoostedGainMode(SX126X_RX_BOOSTED_GAIN);
#endif
#endif

  this->radio_wrapper_ = std::unique_ptr<ConcreteRadioWrapper>(
      new ConcreteRadioWrapper(*this->radio_, this->board_));
  esphome_meshcore_compat::radio_driver.wrapper = this->radio_wrapper_.get();

  this->packet_mgr_ = std::unique_ptr<StaticPoolPacketManager>(
      new StaticPoolPacketManager(PACKET_POOL_SIZE));

  this->mesh_ = std::unique_ptr<EsphomeMesh>(new EsphomeMesh(
      this, *this->radio_wrapper_, this->ms_clock_, this->rng_, this->rtc_clock_,
      *this->packet_mgr_, this->tables_));

  // Seed the RNG before any identity work that might use it.
  this->rng_.begin(esp_random());

  if (!this->load_or_create_identity_()) {
    ESP_LOGE(TAG, "Identity setup failed; mesh stack will stay disabled");
    this->mark_failed();
    return;
  }

  // Restore any previously mesh-learned timestamp from NVS so we don't
  // start from MeshCore's 2024 baseline on every boot. Cheap, fixed
  // 32-bit blob keyed off the node name (so two nodes flashed onto the
  // same board don't share state).
  this->mesh_time_pref_ = global_preferences->make_preference<uint32_t>(
      fnv1_hash(std::string("meshcore.mesh_time.") + this->node_name_));
  uint32_t saved_ts = 0;
  if (this->mesh_time_pref_.load(&saved_ts) && saved_ts >= MESH_TIME_FLOOR) {
    const uint32_t current_ts = this->rtc_clock_.getCurrentTime();
    if (current_ts < saved_ts) {
      this->rtc_clock_.setCurrentTime(saved_ts);
      this->mesh_time_synced_ = true;
      ESP_LOGCONFIG(TAG, "RTC restored from NVS (was behind): %u", (unsigned) saved_ts);
    } else {
      this->mesh_time_synced_ = true;
      ESP_LOGCONFIG(TAG, "RTC preserved (already ahead of NVS): %u (NVS was %u)", (unsigned) current_ts, (unsigned) saved_ts);
    }
  }

  // Decode any channels declared in YAML now that hashing helpers are
  // available. We mirror BaseChatMesh::addChannel's logic so we don't
  // have to inherit from it.
  for (const auto &pc : this->pending_channels_) {
    if (this->channels_.size() >= 16) {  // hard ceiling; tune if needed
      ESP_LOGW(TAG, "channel '%s' dropped: too many channels configured", pc.name.c_str());
      break;
    }
    ChannelDetails ch{};
    memset(ch.channel.secret, 0, sizeof(ch.channel.secret));
    int len = decode_base64(reinterpret_cast<unsigned char *>(const_cast<char *>(pc.psk_base64.data())),
                            pc.psk_base64.size(), ch.channel.secret);
    if (len != 16 && len != 32) {
      ESP_LOGW(TAG, "channel '%s' rejected: PSK must decode to 16 or 32 bytes (got %d)",
               pc.name.c_str(), len);
      continue;
    }
    mesh::Utils::sha256(ch.channel.hash, sizeof(ch.channel.hash), ch.channel.secret, len);
    StrHelper::strncpy(ch.name, pc.name.c_str(), sizeof(ch.name));
    this->channels_.push_back(ch);
    ESP_LOGCONFIG(TAG, "  Channel '%s' loaded (%d-bit PSK)", pc.name.c_str(), len * 8);
  }
  this->pending_channels_.clear();
  this->pending_channels_.shrink_to_fit();

  if (remote_enabled()) {
    remote_login_pref_ = global_preferences->make_preference<uint32_t>(fnv1_hash(std::string("meshcore.remote.login.") + node_name_));
    remote_login_pref_.load(&remote_login_highwater_);
  }
  this->mesh_->begin();
  this->ready_ = true;
  this->stats_start_ms_ = this->last_stats_ms_ = millis();

  // Repeaters announce themselves at boot so other nodes can discover
  // them and route through. Companion nodes stay quiet by default —
  // they don't relay traffic, so polluting the air with adverts buys
  // them nothing and just adds congestion.
  // Note: send_self_advert_() sets last_advert_ms_ on success, so a
  // failed boot advert will be retried by loop() automatically.
  if (this->repeater_) {
    this->send_self_advert_();
  }

  ESP_LOGCONFIG(TAG, "MeshCore ready, pubkey prefix = %02x%02x%02x%02x",
                this->mesh_->self_id.pub_key[0], this->mesh_->self_id.pub_key[1],
                this->mesh_->self_id.pub_key[2], this->mesh_->self_id.pub_key[3]);
}

void MeshCoreComponent::loop() {
  if (this->startup_pending_) {
    bool connected = false;
#ifdef USE_WIFI
    connected = wifi::global_wifi_component != nullptr && wifi::global_wifi_component->is_connected();
#endif
    if (!connected && static_cast<uint32_t>(millis() - this->startup_ms_) < 120000U) return;
    this->startup_pending_ = false;
    ESP_LOGI(TAG, "Starting radio: %s", connected ? "WiFi connected" : "WiFi timeout; offline operation");
    this->start_mesh_();
    return;
  }
  if (!this->ready_) {
    return;
  }
  this->mesh_->loop();
  this->rtc_clock_.tick();

  const uint32_t now = millis();
  if (now - last_stats_ms_ >= 60000U) publish_stats_();
  if (now - this->last_battery_pub_ms_ > 60000U) {
    this->last_battery_pub_ms_ = now;
    this->on_battery_sample_();
  }

  // Periodic self-advert in repeater mode so nodes that boot after we
  // do can discover us without waiting for happenstance traffic.
  // last_advert_ms_ is only advanced on a *successful* send so that a
  // transient packet-pool exhaustion (pool full during a traffic burst)
  // causes a retry rather than silently skipping the whole interval.
  // advert_retry_after_ms_ adds a short backoff so a failed attempt
  // doesn't spam the log on every loop() tick.
  if (this->repeater_ && this->advert_interval_sec_ > 0 &&
      now - this->last_advert_ms_ > this->advert_interval_sec_ * 1000U &&
      now >= this->advert_retry_after_ms_) {
    this->send_self_advert_();
  }
}

void MeshCoreComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "MeshCore:");
  ESP_LOGCONFIG(TAG, "  Node name: %s", this->node_name_.c_str());
  ESP_LOGCONFIG(TAG, "  Frequency: %.4f MHz", (float) LORA_FREQ);
  ESP_LOGCONFIG(TAG, "  Bandwidth: %.2f kHz", (float) LORA_BW);
  ESP_LOGCONFIG(TAG, "  Spreading factor: %d", (int) LORA_SF);
  ESP_LOGCONFIG(TAG, "  Coding rate: 4/%d", (int) LORA_CR);
  ESP_LOGCONFIG(TAG, "  TX power: %d dBm", (int) LORA_TX_POWER);
  ESP_LOGCONFIG(TAG, "  Preamble: %d symbols", (LORA_SF <= 8) ? 32 : 16);
#if defined(USE_SX1262)
  ESP_LOGCONFIG(TAG, "  Pins: SCLK=%d MISO=%d MOSI=%d NSS=%d DIO1=%d RST=%d BUSY=%d",
                P_LORA_SCLK, P_LORA_MISO, P_LORA_MOSI, P_LORA_NSS,
                P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY);
#elif defined(USE_SX1276)
  ESP_LOGCONFIG(TAG, "  Pins: SCLK=%d MISO=%d MOSI=%d NSS=%d DIO0=%d DIO1=%d RST=%d",
                P_LORA_SCLK, P_LORA_MISO, P_LORA_MOSI, P_LORA_NSS,
                P_LORA_DIO_0, (int) P_LORA_DIO_1, P_LORA_RESET);
  if ((int) P_LORA_DIO_1 == RADIOLIB_NC) {
    ESP_LOGCONFIG(TAG, "  (DIO1 not wired, falling back to polling)");
  }
#endif
  ESP_LOGCONFIG(TAG, "  Channels configured: %u", (unsigned) this->channels_.size());
  ESP_LOGCONFIG(TAG, "  Role: %s", this->repeater_ ? "repeater" : "companion");
  if (this->repeater_) {
    ESP_LOGCONFIG(TAG, "  Flood limits: all=%u unscoped=%u advert=%u; regions=%u", flood_max_, flood_max_unscoped_, flood_max_advert_, (unsigned) region_keys_.size());
  }
  if (this->repeater_) {
    if (this->advert_interval_sec_ > 0) {
      ESP_LOGCONFIG(TAG, "  Advert interval: %u s", (unsigned) this->advert_interval_sec_);
    } else {
      ESP_LOGCONFIG(TAG, "  Advert interval: boot only (advert_interval=0)");
    }
  }
  ESP_LOGCONFIG(TAG, "  Identity source: %s",
                this->static_identity_hex_.empty() ? "NVS (auto)" : "YAML private_key");
  if (this->startup_pending_) {
    ESP_LOGCONFIG(TAG, "  Mesh startup pending: waiting for WiFi/IP");
    return;
  }
  ESP_LOGCONFIG(TAG, "  RTC time: %u (%s)",
                (unsigned) this->rtc_clock_.getCurrentTime(),
                this->mesh_time_synced_
                    ? "synced from mesh"
                    : "baseline (waiting for advert)");
  ESP_LOGCONFIG(TAG, "  Mesh ready: %s", YESNO(this->ready_));
}

void MeshCoreComponent::add_channel(const std::string &name, const std::string &psk_base64) {
  this->pending_channels_.push_back({name, psk_base64});
}

bool MeshCoreComponent::send_text_message(const std::string &text) {
  if (this->channels_.empty()) {
    ESP_LOGW(TAG, "send_text_message dropped: no channels configured");
    return false;
  }
  return this->send_text_message(this->channels_.front().name, text);
}

bool MeshCoreComponent::send_text_message(const std::string &channel_name, const std::string &text) {
  if (!this->ready_) {
    ESP_LOGW(TAG, "send_text_message dropped: mesh not ready");
    return false;
  }
  // Locate the configured channel by name.
  const ChannelDetails *channel = nullptr;
  for (const auto &ch : this->channels_) {
    if (channel_name == ch.name) {
      channel = &ch;
      break;
    }
  }
  if (channel == nullptr) {
    ESP_LOGW(TAG, "send_text_message: channel '%s' not configured", channel_name.c_str());
    return false;
  }

  if (text.size() > MESHCORE_MAX_TEXT_LEN) {
    ESP_LOGW(TAG, "send_text_message: trimming '%s' to %u bytes", text.c_str(),
             (unsigned) MESHCORE_MAX_TEXT_LEN);
  }

  // Wire format expected by other MeshCore nodes on PAYLOAD_TYPE_GRP_TXT:
  //   [timestamp(4) | txt_type(1) | "<sender>: <msg>\0"]
  // See BaseChatMesh::sendGroupMessage in the upstream library.
  const std::string &sender = this->node_name_;
  const size_t prefix_len = sender.size() + 2;  // "name: "
  const size_t text_len = std::min(text.size(), MESHCORE_MAX_TEXT_LEN - prefix_len);
  const size_t total = 5 + prefix_len + text_len;

  uint8_t buf[5 + 10 * CIPHER_BLOCK_SIZE + 32];
  const uint32_t ts = this->rtc_clock_.getCurrentTime();
  memcpy(buf, &ts, 4);
  buf[4] = TXT_TYPE_PLAIN;
  memcpy(&buf[5], sender.data(), sender.size());
  buf[5 + sender.size()] = ':';
  buf[5 + sender.size() + 1] = ' ';
  memcpy(&buf[5 + prefix_len], text.data(), text_len);

  mesh::Packet *pkt = this->mesh_->createGroupDatagram(PAYLOAD_TYPE_GRP_TXT, channel->channel, buf, total);
  if (pkt == nullptr) {
    ESP_LOGW(TAG, "send_text_message: packet allocation failed");
    return false;
  }
  this->mesh_->sendFlood(pkt);
  // Dispatcher owns the queued packet and releases it after transmission.
  ESP_LOGD(TAG, "send_text_message flooded on '%s': %s", channel->name, text.c_str());
  return true;
}

// Reject malformed UTF-8 and binary control bytes before crossing the API boundary.
static bool valid_chat_text(const std::string &text) {
  for (size_t i = 0; i < text.size();) {
    const uint8_t a = static_cast<uint8_t>(text[i++]);
    if (a < 0x80) {
      if ((a < 0x20 && a != '\n' && a != '\r' && a != '\t') || a == 0x7f) return false;
      continue;
    }
    unsigned n;
    uint32_t cp, minimum;
    if (a >= 0xc2 && a <= 0xdf) { n = 1; cp = a & 0x1f; minimum = 0x80; }
    else if (a >= 0xe0 && a <= 0xef) { n = 2; cp = a & 0x0f; minimum = 0x800; }
    else if (a >= 0xf0 && a <= 0xf4) { n = 3; cp = a & 7; minimum = 0x10000; }
    else return false;
    if (text.size() - i < n) return false;
    while (n--) {
      const uint8_t b = static_cast<uint8_t>(text[i++]);
      if ((b & 0xc0) != 0x80) return false;
      cp = (cp << 6) | (b & 0x3f);
    }
    if (cp < minimum || cp > 0x10ffff || (cp >= 0xd800 && cp <= 0xdfff)) return false;
  }
  return true;
}

void MeshCoreComponent::on_message_received(const std::string &channel, const std::string &payload, float rssi, float snr) {
  if (!valid_chat_text(payload)) {
    ESP_LOGW(TAG, "Dropping invalid UTF-8 or binary chat payload (%u bytes)", (unsigned) payload.size());
    return;
  }
  ESP_LOGD(TAG, "rx [%s]: '%s' rssi=%.1f snr=%.1f", channel.c_str(), payload.c_str(), rssi, snr);
  if (this->last_message_sensor_ != nullptr) {
    this->last_message_sensor_->publish_last_message(payload);
  }
  if (this->sensors_ != nullptr) {
    this->sensors_->publish_rssi(rssi);
    this->sensors_->publish_snr(snr);
  }
  this->message_callback_.call(channel, payload, rssi, snr);
}

void MeshCoreComponent::on_battery_sample_() {
  if (this->sensors_ == nullptr) {
    return;
  }
  const uint16_t mv = this->board_.getBattMilliVolts();
  if (mv == 0) {
    return;  // not configured on this board
  }
  this->sensors_->publish_battery_voltage(mv / 1000.0f);
}

void MeshCoreComponent::bump_rtc_from_mesh(uint32_t mesh_timestamp) {
  if (mesh_timestamp < MESH_TIME_FLOOR) {
    return;  // not plausible "real world" time, ignore
  }
  const uint32_t now = this->rtc_clock_.getCurrentTime();
  if (mesh_timestamp <= now + MIN_MESH_TIME_BUMP_SEC) {
    return;  // already current enough
  }
  this->rtc_clock_.setCurrentTime(mesh_timestamp);
  this->mesh_time_synced_ = true;
  ESP_LOGD(TAG, "rtc bumped from mesh: %u -> %u (+%u s)",
           (unsigned) now, (unsigned) mesh_timestamp,
           (unsigned) (mesh_timestamp - now));

  // Persist to NVS so we don't fall back to the hard-coded baseline on
  // the next boot. Cheap because the >60s guard keeps writes rare.
  uint32_t blob = mesh_timestamp;
  this->mesh_time_pref_.save(&blob);
  global_preferences->sync();
}

void MeshCoreComponent::send_self_advert_() {
  if (!this->ready_ || !this->mesh_) return;
  uint8_t adv_type = this->repeater_ ? ADV_TYPE_REPEATER : ADV_TYPE_CHAT;

  AdvertDataBuilder builder = this->gps_valid_
      ? AdvertDataBuilder(adv_type, this->node_name_.c_str(), this->gps_lat_, this->gps_lng_)
      : AdvertDataBuilder(adv_type, this->node_name_.c_str());

  uint8_t buf[MAX_ADVERT_DATA_SIZE];
  uint8_t len = builder.encodeTo(buf);

  mesh::Packet *pkt = this->mesh_->createAdvert(this->mesh_->self_id, buf, len);
  if (pkt == nullptr) {
    this->advert_retry_after_ms_ = millis() + 5000U;
    ESP_LOGW(TAG, "self-advert: createAdvert failed (pool free=%d), will retry in 5s",
             this->packet_mgr_->getFreeCount());
    return;
  }
  this->mesh_->sendFlood(pkt);
  // Dispatcher owns the queued packet and releases it after transmission.
  this->last_advert_ms_ = millis();
  this->advert_retry_after_ms_ = 0;
  ESP_LOGD(TAG, "self-advert sent: '%s' type=%d (%u bytes)", this->node_name_.c_str(), adv_type, (unsigned) len);
}

bool MeshCoreComponent::load_or_create_identity_() {
  // 1. YAML-supplied static identity beats everything else. Lets the
  //    operator pin a node's pubkey across reflashes (handy for
  //    contact lists, telemetry routing, dashboards).
  if (!this->static_identity_hex_.empty()) {
    uint8_t blob[PRV_KEY_SIZE + PUB_KEY_SIZE];
    const size_t hex_len = this->static_identity_hex_.size();
    const size_t bytes = hex_len / 2;  // 64 (prv only) or 96 (prv+pub)
    if (!mesh::Utils::fromHex(blob, bytes, this->static_identity_hex_.c_str())) {
      ESP_LOGE(TAG, "private_key hex decode failed; falling back to NVS");
    } else {
      this->mesh_->self_id.readFrom(blob, bytes);
      ESP_LOGCONFIG(TAG, "Loaded static identity from YAML private_key");
      return true;
    }
  }

  // 2. NVS cache. Persists the keypair generated on first boot so we
  //    don't look like a brand-new node to peers after every reset.
  this->identity_pref_ = global_preferences->make_preference<uint8_t[PRV_KEY_SIZE + PUB_KEY_SIZE]>(
      fnv1_hash(std::string("meshcore.identity.") + this->node_name_));

  uint8_t blob[PRV_KEY_SIZE + PUB_KEY_SIZE];
  if (this->identity_pref_.load(&blob)) {
    this->mesh_->self_id.readFrom(blob, sizeof(blob));
    ESP_LOGCONFIG(TAG, "Loaded persistent identity from preferences");
    return true;
  }

  // 3. First boot, no YAML override: generate and cache.
  ESP_LOGCONFIG(TAG, "No identity in preferences, generating a new keypair");
  this->mesh_->self_id = mesh::LocalIdentity(this->mesh_->getRNG());
  if (this->mesh_->self_id.writeTo(blob, sizeof(blob)) != sizeof(blob) ||
      !this->identity_pref_.save(&blob)) {
    ESP_LOGW(TAG, "Failed to persist new identity; will regenerate on next boot");
    // Non-fatal: we can still run, just non-persistent.
  } else {
    global_preferences->sync();
  }
  return true;
}

// ---- EsphomeMesh callbacks ----

void EsphomeMesh::onAdvertRecv(mesh::Packet *packet, const mesh::Identity &id, uint32_t timestamp,
                               const uint8_t *app_data, size_t app_data_len) {
  // Parse using the upstream AdvertDataParser so we display the name cleanly.
  AdvertDataParser parser(app_data, static_cast<uint8_t>(app_data_len));
  const char *name = (parser.isValid() && parser.hasName()) ? parser.getName() : "<unknown>";
  ESP_LOGD(TAG, "advert from %02x%02x%02x%02x: '%s' type=%d%s",
           id.pub_key[0], id.pub_key[1], id.pub_key[2], id.pub_key[3],
           name, parser.getType(),
           parser.hasLatLon() ? " (has GPS)" : "");
  this->owner_->bump_rtc_from_mesh(timestamp);
  if (parser.isValid() && parser.getType() == ADV_TYPE_REPEATER && packet->getPathHashCount() == 0 && !(packet->hasTransportCodes() && packet->transport_codes[0] == 0 && packet->transport_codes[1] == 0)) this->owner_->note_neighbor(id);
}

void EsphomeMesh::onAnonDataRecv(mesh::Packet *packet, const uint8_t *secret,
                                 const mesh::Identity &sender, uint8_t *data, size_t len) {
  if (!owner_->remote_enabled() || len < 5 || packet->hasTransportCodes()) return;
  const uint32_t now = millis();
  if (remote_attempt_ms_ && now - remote_attempt_ms_ < 2000U) return;
  remote_attempt_ms_ = now;
  const auto &password = owner_->remote_password();
  size_t n = strnlen(reinterpret_cast<const char *>(data + 4), len - 4);
  if (n != password.size()) return;
  uint8_t diff = 0;
  for (size_t i = 0; i < n; ++i) diff |= data[4+i] ^ static_cast<uint8_t>(password[i]);
  if (diff) return;
  uint32_t ts;
  memcpy(&ts, data, 4);
  if (!owner_->accept_remote_login_timestamp(ts)) return;
  remote_peer_ = sender;
  memcpy(remote_secret_, secret, PUB_KEY_SIZE);
  remote_active_ = true;
  remote_last_ts_ = ts;
  remote_last_ms_ = now;
  remote_path_len_ = 0xff;
  uint8_t reply[13]{};
  uint32_t reply_ts = getRTCClock()->getCurrentTimeUnique();
  memcpy(reply, &reply_ts, 4);
  reply[6] = 0; // no admin privilege
  reply[7] = 1; // upstream PERM_ACL_READ_ONLY
  getRNG()->random(reply + 8, 4);
  reply[12] = 2;
  reply_remote_(packet, sender, secret, reply, sizeof(reply));
  ESP_LOGI(TAG, "Remote read-only login accepted");
}

bool MeshCoreComponent::accept_remote_login_timestamp(uint32_t ts) {
  if (ts <= remote_login_highwater_) return false;
  if (!remote_login_pref_.save(&ts) || !global_preferences->sync()) return false;
  remote_login_highwater_ = ts;
  return true;
}

void EsphomeMesh::reply_remote_(mesh::Packet *request, const mesh::Identity &peer, const uint8_t *secret, const uint8_t *data, size_t len) {
  if (request->isRouteFlood()) {
    auto *reply = createPathReturn(peer, secret, request->path, request->path_len, PAYLOAD_TYPE_RESPONSE, data, len);
    if (reply) sendFlood(reply, 300, request->getPathHashSize());
  } else {
    auto *reply = createDatagram(PAYLOAD_TYPE_RESPONSE, peer, secret, data, len);
    if (!reply) return;
    if (remote_path_len_ != 0xff) sendDirect(reply, remote_path_, remote_path_len_, 300);
    else sendFlood(reply, 300, request->getPathHashSize());
  }
}

int EsphomeMesh::searchPeersByHash(const uint8_t *hash) {
  if (remote_active_ && millis() - remote_last_ms_ >= 1800000U) {
    remote_active_ = false;
    memset(remote_secret_, 0, sizeof(remote_secret_));
  }
  return owner_->remote_enabled() && remote_active_ && remote_peer_.isHashMatch(hash) ? 1 : 0;
}

void EsphomeMesh::getPeerSharedSecret(uint8_t *dest, int idx) {
  if (idx == 0 && remote_active_) memcpy(dest, remote_secret_, PUB_KEY_SIZE);
}

bool EsphomeMesh::onPeerPathRecv(mesh::Packet *packet, int idx, const uint8_t *secret, uint8_t *path, uint8_t path_len, uint8_t extra_type, uint8_t *extra, size_t extra_len) {
  if (idx == 0 && remote_active_ && mesh::Packet::isValidPathLen(path_len))
    remote_path_len_ = mesh::Packet::copyPath(remote_path_, path, path_len);
  return false;
}

void EsphomeMesh::onPeerDataRecv(mesh::Packet *packet, uint8_t type, int idx, const uint8_t *secret, uint8_t *data, size_t len) {
  if (idx != 0 || !remote_active_ || type != PAYLOAD_TYPE_REQ || len < 5 || packet->hasTransportCodes()) return;
  uint32_t ts;
  memcpy(&ts, data, 4);
  if (ts <= remote_last_ts_) return;
  remote_last_ts_ = ts;
  remote_last_ms_ = millis();
  uint8_t reply[150]{};
  memcpy(reply, &ts, 4);
  size_t reply_len = 0;
  if (data[4] == 1) {
    // MeshCore v1.17.1 RepeaterStats wire layout (little endian).
    struct Stats {
      uint16_t battery, queue;
      int16_t noise, rssi;
      uint32_t rx, tx, airtime, uptime, flood_tx, direct_tx, flood_rx, direct_rx;
      uint16_t errors;
      int16_t snr;
      uint16_t direct_dups, flood_dups;
      uint32_t rx_airtime, rx_errors;
    } stats{};
    static_assert(sizeof(Stats) == 56, "Unexpected repeater status layout");
    stats.battery = owner_->remote_battery();
    stats.queue = _mgr->getOutboundTotal();
    stats.noise = _radio->getNoiseFloor();
    stats.rssi = _radio->getLastRSSI();
    stats.rx = getNumRecvFlood() + getNumRecvDirect();
    stats.tx = getNumSentFlood() + getNumSentDirect();
    stats.airtime = getTotalAirTime() / 1000;
    stats.uptime = millis() / 1000;
    stats.flood_tx = getNumSentFlood(); stats.direct_tx = getNumSentDirect();
    stats.flood_rx = getNumRecvFlood(); stats.direct_rx = getNumRecvDirect();
    stats.errors = _err_flags;
    stats.snr = _radio->getLastSNR() * 4;
    stats.direct_dups = static_cast<SimpleMeshTables *>(getTables())->getNumDirectDups();
    stats.flood_dups = static_cast<SimpleMeshTables *>(getTables())->getNumFloodDups();
    stats.rx_airtime = getReceiveAirTime() / 1000;
    memcpy(reply + 4, &stats, sizeof(stats));
    reply_len = 4 + sizeof(stats);
  } else if (data[4] == 7) {
    int n = snprintf(reinterpret_cast<char *>(reply + 4), sizeof(reply) - 4, "ESPHome MeshCore\\n%.64s\\n", owner_->node_name().c_str());
    if (n > 0) reply_len = 4 + std::min(static_cast<size_t>(n), sizeof(reply) - 5);
  }
  if (reply_len) reply_remote_(packet, remote_peer_, secret, reply, reply_len);
}

int EsphomeMesh::searchChannelsByHash(const uint8_t *hash, mesh::GroupChannel channels[],
                                      int max_matches) {
  int matched = 0;
  for (const auto &ch : this->owner_->channels()) {
    if (memcmp(ch.channel.hash, hash, PATH_HASH_SIZE) == 0) {
      if (matched < max_matches) {
        channels[matched] = ch.channel;
      }
      matched++;
    }
  }
  return std::min(matched, max_matches);
}

void EsphomeMesh::onTraceRecv(mesh::Packet *packet, uint32_t tag, uint32_t auth_code,
                              uint8_t flags, const uint8_t *path_snrs,
                              const uint8_t *path_hashes, uint8_t path_len) {
  // Trace packet has reached us as its final destination -- meaning
  // someone wanted to map a route to this node. The path traversal
  // already happened on its way here (each repeater bumped path_snrs
  // forward as it relayed), so by the time we run the originator has
  // its data. We just log what we saw for the operator.
  //
  // path_snrs[i] is each hop's SNR scaled by 4 (so /4.0f for dB).
  // The final SNR (this node's RX) comes from packet->getSNR().
  ESP_LOGD(TAG, "trace tag=%08x auth=%08x flags=%02x hops=%u final_snr=%.1f dB",
           (unsigned) tag, (unsigned) auth_code, (unsigned) flags,
           (unsigned) path_len, packet->getSNR());
  const uint8_t path_sz = flags & 0x03;
  const uint8_t snrs_count = path_len >> path_sz;
  for (uint8_t i = 0; i < snrs_count; i++) {
    ESP_LOGD(TAG, "  trace hop %u: snr=%.2f dB", (unsigned) i,
             ((int8_t) path_snrs[i]) / 4.0f);
  }
}

void MeshCoreComponent::add_region(const std::string &name) {
  const std::string canonical = name[0] == '#' ? name : "#" + name;
  TransportKey key{};
  SHA256 sha;
  sha.update(canonical.data(), canonical.size());
  sha.finalize(key.key, sizeof(key.key));
  region_keys_.push_back(key);
}

void MeshCoreComponent::note_neighbor(const mesh::Identity &id) {
  const uint32_t now = millis();
  for (auto &n : neighbors_) {
    if (memcmp(n.key, id.pub_key, sizeof(n.key)) == 0) { n.seen = now; return; }
  }
  Neighbor n{};
  memcpy(n.key, id.pub_key, sizeof(n.key));
  n.seen = now;
  if (neighbors_.size() < 32) neighbors_.push_back(n);
  else {
    size_t oldest = 0;
    for (size_t i = 1; i < neighbors_.size(); ++i) if (now - neighbors_[i].seen > now - neighbors_[oldest].seen) oldest = i;
    neighbors_[oldest] = n;
  }
}

void MeshCoreComponent::publish_stats_() {
  const uint32_t now = millis();
  const uint32_t elapsed = now - last_stats_ms_;
  const uint32_t tx = mesh_->getTotalAirTime();
  const uint32_t delta = tx - last_tx_airtime_;
  last_tx_airtime_ = tx;
  last_stats_ms_ = now;
  if (!sensors_) return;
  size_t active = 0;
  for (const auto &n : neighbors_) if (now - n.seen < 7200000U) ++active;
  sensors_->publish_rx_packets(mesh_->getNumRecvFlood() + mesh_->getNumRecvDirect());
  sensors_->publish_tx_packets(mesh_->getNumSentFlood() + mesh_->getNumSentDirect());
  sensors_->publish_forward_allowed(forward_allowed_);
  sensors_->publish_forward_denied(forward_denied_);
  sensors_->publish_tx_airtime(tx / 1000.0f);
  sensors_->publish_rx_airtime(mesh_->getReceiveAirTime() / 1000.0f);
  sensors_->publish_noise_floor(radio_wrapper_->getNoiseFloor());
  sensors_->publish_neighbors(active);
  sensors_->publish_tx_duty_cycle(elapsed ? 100.0f * delta / elapsed : 0.0f);
}

bool MeshCoreComponent::allow_forward(const mesh::Packet *packet) {
  if (!repeater_) return false;
  bool allowed = forwarding_enabled_;
  if (allowed && packet->isRouteFlood()) {
    allowed = !mesh::isFloodHopLimitExceeded(packet, flood_max_, flood_max_unscoped_, flood_max_advert_);
    if (allowed) {
      const uint8_t size = packet->getPathHashSize();
      const uint8_t count = packet->getPathHashCount();
      uint8_t matches = 0;
      if (size < 1 || size > 3) allowed = false;
      else {
        for (uint8_t i = 0; i < count; ++i) if (mesh_->self_id.isHashMatch(packet->path + i * size, size)) ++matches;
        if (matches >= (size == 1 ? 2 : 1)) allowed = false;
      }
    }
    if (allowed && packet->hasTransportCodes()) {
      allowed = false;
      for (const auto &key : region_keys_) {
        if (key.calcTransportCode(packet) == packet->transport_codes[0]) {
          allowed = true;
          break;
        }
      }
    }
  }
  if (allowed) {
    ++forward_allowed_;
    ESP_LOGD(TAG, "fwd allowed: type=%u hops=%u", (unsigned) packet->getPayloadType(), (unsigned) packet->getPathHashCount());
  } else {
    ++forward_denied_;
    ESP_LOGD(TAG, "fwd denied: type=%u hops=%u", (unsigned) packet->getPayloadType(), (unsigned) packet->getPathHashCount());
  }
  return allowed;
}

bool EsphomeMesh::allowPacketForward(const mesh::Packet *packet) {
  return this->owner_->allow_forward(packet);
}

void EsphomeMesh::onGroupDataRecv(mesh::Packet *packet, uint8_t type,
                                  const mesh::GroupChannel &channel, uint8_t *data, size_t len) {
  if (type != PAYLOAD_TYPE_GRP_TXT) {
    return;  // ignore opaque group datagrams for now
  }
  if (len < 6 || data[4] != TXT_TYPE_PLAIN) {
    return;
  }
  // Wire format: [timestamp(4) | txt_type(1) | "sender: text\0"]
  // We just hand the human-readable part straight to the text sensor.
  uint32_t sender_ts;
  memcpy(&sender_ts, data, 4);
  this->owner_->bump_rtc_from_mesh(sender_ts);

  const char *text = reinterpret_cast<const char *>(&data[5]);
  std::string payload(text, strnlen(text, len - 5));
  const float rssi = this->_radio->getLastRSSI();
  const float snr = this->_radio->getLastSNR();

  std::string channel_name = "Unknown";
  for (const auto &ch : this->owner_->channels()) {
    if (memcmp(ch.channel.hash, channel.hash, PATH_HASH_SIZE) == 0) {
      channel_name = ch.name;
      break;
    }
  }

  this->owner_->on_message_received(channel_name, payload, rssi, snr);
}

}  // namespace meshcore
}  // namespace esphome
