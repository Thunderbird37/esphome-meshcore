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
#include <lwip/sockets.h>
#include <lwip/inet.h>
#include <fcntl.h>
#include <errno.h>
#include <algorithm>
#include <cstddef>
#include <nvs.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <array>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore";

// Arduino-compatible reset breadcrumbs. No panic hooks, heap allocation, flash
// writes or RF traffic in the recorder. RTC slow memory may survive a warm
// reset, but not every reset type. Only the normal component task writes it.
namespace {
enum class CrashStage : uint32_t {
  Idle, Startup, Clock, RadioMonitor, MeshLoop, TcpLoop, TcpCommand,
  TcpFrame, Advert, DiscoveryStart, DiscoveryRx, RxPacket, RxAdvert,
  RxControl, RxGroup, RxPeer, RxAnon, SaveContacts, SaveInbox, Stats, TxLog,
  ContactUpdate, AdvertPath, ContactValidate, ContactInsert, ContactWrite, ContactPush
};
constexpr uint32_t CRASH_MAGIC = 0x4d435231U;
struct CrashBreadcrumb {
  uint32_t magic, inverse, stage, detail, stage_ms;
  uint32_t cmd, cmd_ms, operation, operation_ms, rx, rx_ms;
};
RTC_NOINIT_ATTR static volatile CrashBreadcrumb crash_crumb;
static char crash_summary[251] = "No reset report yet";
static bool crash_record_ready = false;

const char *crash_stage_name(uint32_t v) {
  switch (static_cast<CrashStage>(v)) {
    case CrashStage::Idle: return "idle/outside MeshCore";
    case CrashStage::Startup: return "startup";
    case CrashStage::Clock: return "clock";
    case CrashStage::RadioMonitor: return "radio monitor";
    case CrashStage::MeshLoop: return "mesh dispatch";
    case CrashStage::TcpLoop: return "TCP loop";
    case CrashStage::TcpCommand: return "TCP command";
    case CrashStage::TcpFrame: return "TCP frame";
    case CrashStage::Advert: return "self advert";
    case CrashStage::DiscoveryStart: return "discovery start";
    case CrashStage::DiscoveryRx: return "discovery receive";
    case CrashStage::RxPacket: return "RX packet";
    case CrashStage::RxAdvert: return "RX advert";
    case CrashStage::RxControl: return "RX control";
    case CrashStage::RxGroup: return "RX group";
    case CrashStage::RxPeer: return "RX peer";
    case CrashStage::RxAnon: return "RX anonymous";
    case CrashStage::SaveContacts: return "save contacts";
    case CrashStage::SaveInbox: return "save inbox";
    case CrashStage::Stats: return "publish stats";
    case CrashStage::TxLog: return "TX completion";
    case CrashStage::ContactUpdate: return "contact update";
    case CrashStage::AdvertPath: return "advert path cache";
    case CrashStage::ContactValidate: return "contact validate";
    case CrashStage::ContactInsert: return "contact insert";
    case CrashStage::ContactWrite: return "contact write";
    case CrashStage::ContactPush: return "contact push";
    default: return "invalid";
  }
}
class CrashScope {
 public:
  explicit CrashScope(CrashStage stage, uint32_t detail = 0)
      : previous_stage_(crash_crumb.stage), previous_detail_(crash_crumb.detail),
        previous_ms_(crash_crumb.stage_ms), active_(crash_record_ready) {
    if (!active_) return;
    crash_crumb.detail = detail;
    crash_crumb.stage_ms = millis();
    crash_crumb.stage = static_cast<uint32_t>(stage);
  }
  ~CrashScope() {
    if (!active_) return;
    crash_crumb.detail = previous_detail_;
    crash_crumb.stage_ms = previous_ms_;
    crash_crumb.stage = previous_stage_;
  }
  CrashScope(const CrashScope &) = delete;
  CrashScope &operator=(const CrashScope &) = delete;
 private:
  uint32_t previous_stage_, previous_detail_, previous_ms_;
  bool active_;
};
void crash_note_operation(CrashStage stage, uint32_t detail) {
  if (!crash_record_ready) return;
  crash_crumb.operation = (static_cast<uint32_t>(stage) << 16) | (detail & 0xffffU);
  crash_crumb.operation_ms = millis();
}
void crash_begin_boot() {
  const auto reason = esp_reset_reason();
  const bool abnormal = reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
                        reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT;
  if (abnormal && crash_crumb.magic == CRASH_MAGIC && crash_crumb.inverse == ~CRASH_MAGIC &&
      crash_crumb.stage <= static_cast<uint32_t>(CrashStage::ContactPush)) {
    snprintf(crash_summary, sizeof(crash_summary),
             "reset=%u stage=%s detail=0x%lx at=%lums; last TCP=0x%lx at=%lums; op=%s/%lu at=%lums; last RX=0x%lx at=%lums",
             (unsigned) reason, crash_stage_name(crash_crumb.stage), (unsigned long)crash_crumb.detail,
             (unsigned long)crash_crumb.stage_ms, (unsigned long)crash_crumb.cmd,
             (unsigned long)crash_crumb.cmd_ms, crash_stage_name(crash_crumb.operation >> 16),
             (unsigned long)(crash_crumb.operation & 0xffffU), (unsigned long)crash_crumb.operation_ms,
             (unsigned long)crash_crumb.rx, (unsigned long)crash_crumb.rx_ms);
    ESP_LOGW(TAG, "Previous boot breadcrumbs (not a stacktrace): %s", crash_summary);
  } else {
    snprintf(crash_summary, sizeof(crash_summary), "reset=%u; %s", (unsigned)reason,
             abnormal ? "no valid retained breadcrumbs" : "no panic/watchdog report for previous boot");
  }
  // Invalidate before initialization; publish the magic last.
  crash_crumb.magic = 0;
  crash_crumb.stage = 0; crash_crumb.detail = 0; crash_crumb.stage_ms = 0;
  crash_crumb.cmd = 0xff; crash_crumb.cmd_ms = 0;
  crash_crumb.operation = 0; crash_crumb.operation_ms = 0;
  crash_crumb.rx = 0; crash_crumb.rx_ms = 0;
  crash_crumb.inverse = ~CRASH_MAGIC;
  crash_crumb.magic = CRASH_MAGIC;
  crash_record_ready = true;
}
}  // namespace

// Pool of packet buffers shared by the mesh stack.  Increased from the
// default 16 to accommodate higher traffic loads (periodic self-adverts,
// table updates, concurrent group messages).  Adjust if RAM is constrained.
// Each mesh::Packet is ~256 bytes; 96 slots costs ~24 KB of heap.
static constexpr int PACKET_POOL_SIZE = 96;

// Max text body for a group message, matching BaseChatMesh's MAX_TEXT_LEN
// (10 * CIPHER_BLOCK_SIZE = 160). Defined locally so we don't have to
// pull in all of BaseChatMesh.h just for one constant.
static constexpr size_t MESHCORE_MAX_TEXT_LEN = 10 * CIPHER_BLOCK_SIZE;
static bool valid_chat_text(const std::string &text);

// "Real world" floor for accepting mesh-learned timestamps: 2024-01-01
// 00:00:00 UTC. Stops a misbehaving / freshly-booted peer from
// fast-forwarding our clock to junk values. MeshCore's own RTC bootstrap
// uses 2024-05-15 (1715770351); we go a few months earlier so our
// floor always trails the upstream baseline by a comfortable margin.
static constexpr uint32_t MESH_TIME_FLOOR = 1704067200U;

// Minimum delta in seconds between the incoming timestamp and the
// current RTC before we bother bumping. Keeps small jitter from
// constantly re-writing NVS as adverts arrive.
// RF timestamps are intentionally not used to adjust the station clock.

void RadioRxDiagnostics::record(int16_t error, bool starting) {
  if (error == RADIOLIB_ERR_NONE) return;
  const uint32_t now = millis();
  if (starting) ++start;
  if (error == RADIOLIB_ERR_CRC_MISMATCH) ++crc;
  else if (error == RADIOLIB_ERR_LORA_HEADER_DAMAGED) ++header;
  else if (error == RADIOLIB_ERR_SPI_CMD_INVALID || error == RADIOLIB_ERR_SPI_CMD_FAILED ||
           error == RADIOLIB_ERR_SPI_CMD_TIMEOUT) ++spi;
  else ++other;
  has_error = true;
  last_error = error;
  last_error_ms = now;
  // Preserve every count, limit logging overhead during persistent errors.
  if (!logged || now - last_log_ms >= 5000U) {
    ESP_LOGW(TAG, "Radio %s error=%d at uptime=%u ms (suppressed=%u)",
             starting ? "startReceive" : "readData", static_cast<int>(error),
             static_cast<unsigned>(now), static_cast<unsigned>(suppressed));
    logged = true;
    last_log_ms = now;
    suppressed = 0;
  } else ++suppressed;
}

// ---- MeshCoreComponent ----

void MeshCoreComponent::setup() {
  crash_begin_boot();
  if (last_message_sensor_) last_message_sensor_->publish_crash_summary(crash_summary);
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
  CrashScope trace(CrashStage::Startup);
  ESP_LOGCONFIG(TAG, "Setting up MeshCore hub '%s'...", this->node_name_.c_str());

  this->board_.begin();
  this->rtc_clock_.setCurrentTime(build_epoch_);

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
  // Upstream v1.17.1 leaves n_recv_errors uninitialized.
  this->radio_wrapper_->resetStats();
  this->radio_->diagnostics = RadioRxDiagnostics{};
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

  // Do not import the old, unauthenticated mesh-learned timestamp.
  mesh_time_pref_ = global_preferences->make_preference<uint32_t>(
      fnv1_hash(std::string("meshcore.trusted_time.v2.") + storage_id()));
  uint32_t saved_ts = 0;
  if (mesh_time_pref_.load(&saved_ts) && saved_ts >= build_epoch_) {
    rtc_clock_.setCurrentTime(saved_ts);
    last_time_save_ = saved_ts;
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
  tcp_yaml_channels_ = channels_.size();
  if (!tcp_allowed_client_.empty()) {
    // Both tables fit in separate bounded blocks; no doubling/copy during RX.
    ESP_LOGI(TAG, "Contacts: %u bytes; advert paths: %u bytes; sync/TCP TX: %u bytes; capacity: %u contacts",
             (unsigned)(sizeof(TcpContact)*TCP_CONTACT_LIMIT),
             (unsigned)(sizeof(TcpAdvertPath)*TCP_CONTACT_LIMIT),
             (unsigned)(sizeof(uint16_t)*TCP_CONTACT_LIMIT + TCP_TX_LIMIT), (unsigned)TCP_CONTACT_LIMIT);
    tcp_tx_.reset(new (std::nothrow) uint8_t[TCP_TX_LIMIT]);
    if (!tcp_tx_ || !tcp_contacts_.init() || !tcp_advert_paths_.init() || !tcp_contact_sync_.init()) {
      ESP_LOGE(TAG, "TCP/contact allocation failed; component stopped, NVS retained");
      mark_failed(); return;
    }
    ESP_LOGI(TAG, "Contact tables allocated: free heap=%u, largest block=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    tcp_load_channels_();
    if (!tcp_load_contacts_()) { mark_failed(); return; }
    tcp_load_messages_();
  }
  poll_clock_();

  if (remote_enabled()) {
    remote_login_pref_ = global_preferences->make_preference<uint32_t>(fnv1_hash(std::string("meshcore.remote.login.") + storage_id()));
    remote_login_pref_.load(&remote_login_highwater_);
  }
  this->mesh_->begin();
  this->ready_ = true;
  this->stats_start_ms_ = this->last_stats_ms_ = millis();

  // Boot announces locally; OTA/restarts must not flood the regional mesh.
  last_zero_hop_advert_ms_ = last_flood_advert_ms_ = millis();
  if (repeater_) send_self_advert_(false);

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
  // While retuned, only the RF test owns the radio. No Mesh/TCP dispatch.
  if (this->service_rf_test_()) {
    this->rtc_clock_.tick();
    return;
  }
  if (!temporary_name_.empty() && millis() - temporary_name_started_ >= 1800000U) {
    temporary_name_.clear();
    restore_advert_pending_ = true;
    ESP_LOGI(TAG, "Temporary node name expired; restored YAML name");
  }
  { CrashScope trace(CrashStage::Clock); this->poll_clock_(); }
  { CrashScope trace(CrashStage::RadioMonitor); this->update_radio_reference_(); this->poll_radio_monitor_(); }
  { CrashScope trace(CrashStage::MeshLoop); this->mesh_->loop(); }
  this->rtc_clock_.tick();
  { CrashScope trace(CrashStage::TcpLoop); this->tcp_loop_(); }
#if defined(USE_MESHCORE_OBSERVER) && defined(USE_TIME) && defined(USE_WIFI)
  if (observer_.enabled() && clock_from_source_ && time_source_ && time_source_->now().is_valid() &&
      wifi::global_wifi_component && wifi::global_wifi_component->is_connected()) {
    // Only the component task reads live radio/dispatcher counters. Copy a
    // small snapshot; the MQTT worker never accesses radio or mesh objects.
    const uint32_t observer_now = millis();
    if (!observer_stats_sampled_ || observer_now - observer_stats_ms_ >= 30000U) {
      observer_wire::HardwareStats stats;
      stats.packets_sent = mesh_->getNumSentFlood() + mesh_->getNumSentDirect();
      stats.packets_received = mesh_->getNumRecvFlood() + mesh_->getNumRecvDirect();
      stats.recv_errors = radio_wrapper_->getPacketsRecvErrors();
      stats.tx_air_secs = mesh_->getTotalAirTime() / 1000U;
      stats.rx_air_secs = mesh_->getReceiveAirTime() / 1000U;
      stats.errors = mesh_->_err_flags;
      stats.noise_floor = radio_wrapper_->getNoiseFloor();
#ifdef PIN_VBAT_READ
      stats.battery_mv = board_.getBattMilliVolts();
#endif
      stats.forwarding = repeater_ && forwarding_enabled_;
      stats.valid = true;
      observer_.update_stats(stats);
      observer_stats_sampled_ = true;
      observer_stats_ms_ = observer_now;
    }
    static const std::string radio_info = [] {
      char info[64];
      snprintf(info, sizeof(info), "%.6f,%.1f,%d,%d",
               double(LORA_FREQ), double(LORA_BW), int(LORA_SF), int(LORA_CR));
      return std::string(info);
    }();
    observer_.start(mesh_->self_id, node_name_, firmware_version_, radio_info, build_epoch_ - 86400U);
    // Initial RF advert may have preceded TLS/time sync. Reannounce once per
    // boot after the broker is online, never on every token renewal.
    if (repeater_ && observer_.publishes_own_adverts() && observer_.connected() &&
        !observer_boot_advert_ && observer_now - last_zero_hop_advert_ms_ >= 5000U &&
        observer_now - last_flood_advert_ms_ >= 5000U &&
        send_self_advert_(false)) observer_boot_advert_ = true;
  }
#endif
  if (tcp_contacts_dirty_ && millis() - tcp_contacts_dirty_ms_ >= 30000U) tcp_save_contacts_();
  if (tcp_messages_dirty_ && millis() - tcp_messages_dirty_ms_ >= (tcp_messages_retry_ ? 60000U : 30000U)) tcp_save_messages_();

  const uint32_t now = millis();
  if (discovery_active_ && now - discovery_started_ms_ >= 60000U) { discovery_active_ = false; publish_discovery_(); }
  if (now - last_stats_ms_ >= 60000U) publish_stats_();
  if (now - this->last_battery_pub_ms_ > 60000U) {
    this->last_battery_pub_ms_ = now;
    this->on_battery_sample_();
  }

  // Reannounce the canonical name once after automatic alias expiry. No flood
  // is needed for the local observer; normal schedules remain independent.
  if (restore_advert_pending_ && now - last_zero_hop_advert_ms_ >= 5000U &&
      now - last_flood_advert_ms_ >= 5000U && send_self_advert_(false))
    restore_advert_pending_ = false;

  // Independent schedules and wrap-safe elapsed timers.
  if (repeater_) {
    // Upstream createAdvert() signs a seconds-resolution timestamp.
    // Separate the two classes so identical adverts cannot suppress a flood.
    const bool flood_due = (flood_retry_pending_ && now - flood_retry_ms_ >= 5000U) ||
        (!flood_retry_pending_ && flood_advert_interval_sec_ &&
         now - last_flood_advert_ms_ >= flood_advert_interval_sec_ * 1000U);
    const bool local_due = (zero_hop_retry_pending_ && now - zero_hop_retry_ms_ >= 5000U) ||
        (!zero_hop_retry_pending_ && zero_hop_advert_interval_sec_ &&
         now - last_zero_hop_advert_ms_ >= zero_hop_advert_interval_sec_ * 1000U);
    if (flood_due && now - last_zero_hop_advert_ms_ >= 5000U)
      send_self_advert_(true);
    else if (local_due && !flood_due && now - last_flood_advert_ms_ >= 5000U)
      send_self_advert_(false);
  }
}

void MeshCoreComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "MeshCore:");
  ESP_LOGCONFIG(TAG, "  Previous boot: %s", crash_summary);
  ESP_LOGCONFIG(TAG, "  Node name: %s", this->node_name_.c_str());
  ESP_LOGCONFIG(TAG, "  Storage ID: %s", this->storage_id().c_str());
  ESP_LOGCONFIG(TAG, "  Originated flood path hash size: %u bytes", (unsigned)path_hash_size_);
  ESP_LOGCONFIG(TAG, "  TCP companion: %s", tcp_allowed_client_.empty() ? "disabled" : "enabled (IPv4 allowlist)");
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
  if (!tcp_allowed_client_.empty()) ESP_LOGCONFIG(TAG, "  TCP cache-only: %s", YESNO(contact_cache_only_));
  if (!tcp_allowed_client_.empty()) ESP_LOGCONFIG(TAG, "  TCP contacts: %u/%u, auto-add flags=0x%02x max hops=%u", (unsigned)tcp_contacts_.size(), (unsigned)TCP_CONTACT_LIMIT, contact_prefs_.flags, contact_prefs_.max_hops);
  if (!tcp_allowed_client_.empty()) ESP_LOGCONFIG(TAG, "  TCP offline inbox: %u shared entries, flash persistence %s", (unsigned) TCP_INBOX_LIMIT, tcp_persist_messages_ ? "enabled" : "disabled");
  ESP_LOGCONFIG(TAG, "  Role: %s", this->repeater_ ? "repeater" : "companion");
  if (this->repeater_) {
    ESP_LOGCONFIG(TAG, "  Flood limits: all=%u unscoped=%u advert=%u; regions=%u", flood_max_, flood_max_unscoped_, flood_max_advert_, (unsigned) region_keys_.size());
  }
  if (this->repeater_) {
    ESP_LOGCONFIG(TAG, "  Zero-hop advert interval: %u s (0 = disabled)", (unsigned) zero_hop_advert_interval_sec_);
    ESP_LOGCONFIG(TAG, "  Flood advert interval: %u s (0 = disabled)", (unsigned) flood_advert_interval_sec_);
    ESP_LOGCONFIG(TAG, "  Neighbor timeout: %u s", (unsigned) (neighbor_timeout_ms_ / 1000U));
  }
  ESP_LOGCONFIG(TAG, "  Identity source: %s",
                this->static_identity_hex_.empty() ? "NVS (auto)" : "YAML private_key");
  if (this->startup_pending_) {
    ESP_LOGCONFIG(TAG, "  Mesh startup pending: waiting for WiFi/IP");
    return;
  }
  ESP_LOGCONFIG(TAG, "  RTC time: %u (%s)",
                (unsigned) this->rtc_clock_.getCurrentTime(),
                trusted_clock_ ? (clock_from_source_ ? "ESPHome time source" : "allowed app")
                    : "build / last trusted time, awaiting sync");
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

bool MeshCoreComponent::send_text_message(const std::string &channel_name, const std::string &text, uint32_t timestamp, const TransportKey *override_scope) {
  if (!this->ready_ || rf_active_ || rf_requested_) {
    ESP_LOGW(TAG, "send_text_message dropped: mesh not ready or RF test");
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

  const std::string &sender = this->node_name();
  const size_t prefix_len = sender.size() + 2;
  if (prefix_len >= MESHCORE_MAX_TEXT_LEN || text.empty() ||
      text.size() > MESHCORE_MAX_TEXT_LEN - prefix_len || !valid_chat_text(text) || !valid_chat_text(sender)) {
    ESP_LOGW(TAG, "send_text_message: invalid or oversized text");
    return false;
  }
  const size_t text_len = text.size();
  const size_t total = 5 + prefix_len + text_len;

  uint8_t buf[5 + 10 * CIPHER_BLOCK_SIZE + 32];
  const uint32_t ts = timestamp ? timestamp : this->rtc_clock_.getCurrentTimeUnique();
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
  // A YAML channel scope is authoritative; an allowed TCP override is
  // used only for channels without a fixed scope.
  const TransportKey *scope = override_scope;
  for (const auto &entry : channel_scopes_) {
    if (entry.name == channel_name) { scope = &entry.key; break; }
  }
  if (scope && !scope->isNull()) {
    uint16_t codes[2]{scope->calcTransportCode(pkt), 0};
    this->mesh_->sendFlood(pkt, codes, 0U, path_hash_size_);
  } else {
    this->mesh_->sendFlood(pkt, uint32_t{0}, path_hash_size_);
  }
  ESP_LOGD(TAG, "send_text_message flooded on '%s' (%s, hash=%u)", channel->name,
           scope && !scope->isNull() ? "scoped" : "unscoped", (unsigned)path_hash_size_);
  return true;
}

// Reject malformed UTF-8 and binary control bytes before crossing the API boundary.
static bool valid_chat_text(const std::string &text) {
  return contact_safety::valid_text(text.data(), text.size());
}


void MeshCoreComponent::tcp_close_client_() {
  if (tcp_client_ >= 0) lwip_close(tcp_client_);
  tcp_client_ = -1;
  tcp_started_ = false;
  tcp_raw_reported_ = tcp_raw_drop_reported_ = false;
  discovery_from_app_ = false;
  tcp_app_version_ = 3;
  memset(tcp_scope_.key, 0, sizeof(tcp_scope_.key));
  tcp_unscoped_ = false;
  tcp_remote_.command = 0;
  tcp_guests_.clear(); tcp_guest_last_send_ = 0;
  tcp_contact_sync_active_ = false; tcp_contact_sync_.clear(); tcp_contact_sync_pos_ = 0;
  tcp_rx_.clear();
  tcp_tx_size_ = 0;
}

void MeshCoreComponent::tcp_close_() {
  tcp_close_client_();
  if (tcp_server_ >= 0) lwip_close(tcp_server_);
  tcp_server_ = -1;
}

void MeshCoreComponent::on_shutdown() {
#ifdef USE_MESHCORE_OBSERVER
  observer_.shutdown();
#endif
  if (tcp_contacts_dirty_) tcp_save_contacts_();
  if (tcp_messages_dirty_) tcp_save_messages_();
  tcp_close_();
}

bool MeshCoreComponent::tcp_frame_(const uint8_t *data, size_t len) {
  CrashScope trace(CrashStage::TcpFrame, static_cast<uint32_t>(len));
  if (tcp_client_ < 0 || !tcp_tx_ || !len || len > 176) return false;
  if (tcp_tx_size_ + len + 3 > TCP_TX_LIMIT) { tcp_close_client_(); return false; }
  auto *frame = tcp_tx_.get() + tcp_tx_size_;
  frame[0] = '>';
  frame[1] = static_cast<uint8_t>(len);
  frame[2] = static_cast<uint8_t>(len >> 8);
  memcpy(frame + 3, data, len);
  tcp_tx_size_ += len + 3;
  return true;
}

// The companion app reserves slot zero for Public. Keep the actual YAML
// vector order unchanged, including the default channel used by HA actions.
size_t MeshCoreComponent::tcp_slot_count_() const { return 16; }

const ChannelDetails *MeshCoreComponent::tcp_channel_at_(size_t slot) const {
  if (slot >= 16) return nullptr;
  size_t private_slot = 1;
  for (size_t i = 0; i < tcp_yaml_channels_; ++i) {
    const auto &ch = channels_[i];
    if (strcmp(ch.name, "Public") == 0) {
      if (slot == 0) return &ch;
    } else if (slot == private_slot++) return &ch;
  }
  if (tcp_dynamic_[slot].name[0]) {
    for (size_t i = tcp_yaml_channels_; i < channels_.size(); ++i)
      if (strcmp(channels_[i].name, tcp_dynamic_[slot].name) == 0) return &channels_[i];
  }
  return nullptr;
}

void MeshCoreComponent::tcp_load_channels_() {
  if (!tcp_channel_edits_) return;
  for (size_t slot = 0; slot < 16; ++slot) {
    if (tcp_channel_at_(slot)) continue;
    auto pref = global_preferences->make_preference<StoredChannel>(fnv1_hash("meshcore.tcp.channel.v1." + storage_id() + "." + std::to_string(slot)));
    StoredChannel rec{};
    const uint8_t public_key[16]{0x8b,0x33,0x87,0xe9,0xc5,0xcd,0xea,0x6a,0xc9,0xe5,0xed,0xba,0xa1,0x15,0xcd,0x72};
    if (!pref.load(&rec)) {
      // App-only configuration: offer the standard Public channel on first boot.
      // An explicitly saved empty slot is a tombstone; never recreate it here.
      if (slot != 0 || tcp_yaml_channels_ != 0) continue;
      rec.version = 1;
      memcpy(rec.name, "Public", sizeof("Public"));
      memcpy(rec.key, public_key, sizeof(rec.key));
    }
    if (rec.version != 1 || !memchr(rec.name, 0, sizeof(rec.name)) || !rec.name[0]) continue;
    if (!valid_chat_text(rec.name)) continue;
    if ((slot == 0) != (strcmp(rec.name, "Public") == 0)) continue;
    if (slot == 0 && memcmp(rec.key, public_key, 16) != 0) continue;
    bool duplicate = false;
    for (const auto &ch : channels_) if (strcmp(ch.name, rec.name) == 0 || memcmp(ch.channel.secret, rec.key, 16) == 0) duplicate = true;
    if (duplicate) continue;
    tcp_dynamic_[slot] = rec;
    tcp_rebuild_channels_();
  }
}

void MeshCoreComponent::tcp_rebuild_channels_() {
  channels_.resize(tcp_yaml_channels_);
  for (size_t slot = 0; slot < 16; ++slot) {
    auto &rec = tcp_dynamic_[slot];
    if (!rec.name[0] || tcp_channel_at_(slot)) continue;
    ChannelDetails ch{};
    memcpy(ch.name, rec.name, sizeof(ch.name));
    memcpy(ch.channel.secret, rec.key, 16);
    mesh::Utils::sha256(ch.channel.hash, sizeof(ch.channel.hash), ch.channel.secret, 16);
    channels_.push_back(ch);
  }
}

bool MeshCoreComponent::tcp_save_channel_(size_t slot, const std::string &name, const uint8_t *key) {
  if (!tcp_channel_edits_ || slot >= 16 || name.size() > 31) return false;
  const auto *existing = tcp_channel_at_(slot);
  for (size_t i = 0; i < tcp_yaml_channels_; ++i) if (existing == &channels_[i]) return false;
  if ((slot == 0 && !name.empty() && name != "Public") || (slot != 0 && name == "Public")) return false;
  for (const auto &ch : channels_) {
    if (&ch == existing || name.empty()) continue;
    if (name == ch.name || memcmp(key, ch.channel.secret, 16) == 0) return false;
  }
  StoredChannel rec{};
  rec.version = 1;
  memcpy(rec.name, name.data(), name.size());
  if (!name.empty()) memcpy(rec.key, key, 16);
  auto pref = global_preferences->make_preference<StoredChannel>(fnv1_hash("meshcore.tcp.channel.v1." + storage_id() + "." + std::to_string(slot)));
  if (!pref.save(&rec) || !global_preferences->sync()) return false;
  tcp_dynamic_[slot] = rec;
  tcp_rebuild_channels_();
  // Never associate queued chat from an old key with a newly assigned slot.
  tcp_inbox_.erase(std::remove_if(tcp_inbox_.begin(), tcp_inbox_.end(),
      [slot](const TcpChat &msg) { return msg.channel == slot; }), tcp_inbox_.end());
  tcp_messages_changed_();
  return true;
}

int MeshCoreComponent::tcp_slot_for_(const std::string &name) const {
  for (size_t slot = 0; slot < tcp_slot_count_(); ++slot) {
    const auto *ch = tcp_channel_at_(slot);
    if (ch && name == ch->name) return static_cast<int>(slot);
  }
  return -1;
}

void MeshCoreComponent::queue_tcp_chat(const std::string &channel, const std::string &payload, uint32_t timestamp, int8_t snr, uint8_t path) {
  if (tcp_allowed_client_.empty() || payload.empty() || payload.size() > 160 || !valid_chat_text(payload)) return;
  const int slot = tcp_slot_for_(channel);
  if (slot < 0) return;
  if (!tcp_inbox_make_room_(false)) return;
  tcp_inbox_.push_back(TcpChat{static_cast<uint8_t>(slot), path, snr, timestamp, payload});
  tcp_messages_changed_();
  if (tcp_started_) { const uint8_t waiting = 0x83; tcp_frame_(&waiting, 1); }
}

void MeshCoreComponent::tcp_loop_() {
  if (tcp_allowed_client_.empty()) return;
#ifdef USE_WIFI
  if (!wifi::global_wifi_component || !wifi::global_wifi_component->is_connected()) {
    if (tcp_server_ >= 0 || tcp_client_ >= 0) tcp_close_();
    return;
  }
#else
  return;
#endif
  const uint32_t now = millis();
  if (tcp_server_ < 0) {
    if (tcp_retry_ms_ && now - tcp_retry_ms_ < 5000U) return;
    tcp_retry_ms_ = now;
    tcp_server_ = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (tcp_server_ < 0) return;
    int yes = 1;
    lwip_setsockopt(tcp_server_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(tcp_port_);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (lwip_fcntl(tcp_server_, F_SETFL, O_NONBLOCK) < 0 ||
        lwip_bind(tcp_server_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0 ||
        lwip_listen(tcp_server_, 1) < 0) {
      tcp_close_();
      ESP_LOGW(TAG, "TCP companion listener failed; retrying");
      return;
    }
    ESP_LOGI(TAG, "TCP companion listening on port %u (one allowed IPv4)", tcp_port_);
  }
  sockaddr_in peer{};
  socklen_t peer_len = sizeof(peer);
  int fd = lwip_accept(tcp_server_, reinterpret_cast<sockaddr *>(&peer), &peer_len);
  if (fd >= 0) {
    if (tcp_client_ >= 0 || peer.sin_family != AF_INET ||
        peer.sin_addr.s_addr != inet_addr(tcp_allowed_client_.c_str()) ||
        lwip_fcntl(fd, F_SETFL, O_NONBLOCK) < 0) {
      lwip_close(fd);
    } else {
      tcp_client_ = fd;
      tcp_last_io_ = now;
      ESP_LOGI(TAG, "TCP companion client connected");
    }
  }
  if (tcp_client_ < 0) return;
  tcp_guests_.erase(std::remove_if(tcp_guests_.begin(), tcp_guests_.end(), [now](const PendingGuest &p) {
    if (now - p.started < 60000U) return false;
    ESP_LOGI(TAG, "Guest query expired peer=%02x%02x%02x tag=%u", p.key[0],p.key[1],p.key[2],(unsigned)p.tag);
    return true;
  }), tcp_guests_.end());
  if (now - tcp_last_io_ >= 120000U) { tcp_close_client_(); return; }
  if (tcp_tx_size_) {
    int n = lwip_send(tcp_client_, tcp_tx_.get(), tcp_tx_size_, 0);
    if (n > 0) {
      tcp_tx_size_ -= n;
      memmove(tcp_tx_.get(), tcp_tx_.get() + n, tcp_tx_size_);
      tcp_last_io_ = now;
    }
    else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) { tcp_close_client_(); return; }
  }
  tcp_pump_contacts_();
  if (tcp_client_ < 0 || tcp_contact_sync_active_) return;
  uint8_t buf[256];
  int n = lwip_recv(tcp_client_, buf, sizeof(buf), 0);
  if (n == 0) { tcp_close_client_(); return; }
  if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) { tcp_close_client_(); return; }
  if (n > 0) {
    tcp_last_io_ = now;
    if (tcp_rx_.size() + n > 1024) { tcp_close_client_(); return; }
    tcp_rx_.insert(tcp_rx_.end(), buf, buf + n);
  }
  for (int frames = 0; frames < 4 && tcp_client_ >= 0 && !tcp_contact_sync_active_ && tcp_rx_.size() >= 3; ++frames) {
    size_t len = tcp_rx_[1] | (static_cast<size_t>(tcp_rx_[2]) << 8);
    if (tcp_rx_[0] != '<' || !len || len > 176) { tcp_close_client_(); return; }
    if (tcp_rx_.size() < len + 3) break;
    uint8_t cmd[176];
    memcpy(cmd, tcp_rx_.data() + 3, len);
    tcp_rx_.erase(tcp_rx_.begin(), tcp_rx_.begin() + len + 3);
    tcp_command_(cmd, len);
  }
}



size_t MeshCoreComponent::make_telemetry_(uint8_t *out, size_t cap) {
  size_t pos = 0;
  auto lpp16 = [&](uint8_t channel, uint8_t type, uint16_t value) {
    if (pos + 4 > cap) return;
    out[pos++] = channel; out[pos++] = type;
    out[pos++] = static_cast<uint8_t>(value >> 8); out[pos++] = static_cast<uint8_t>(value);
  };
  const uint16_t mv = board_.getBattMilliVolts();
  if (mv) lpp16(1, 0x74, mv / 10);
  const float chip = board_.getMCUTemperature();
  if (std::isfinite(chip) && chip >= -3276.8f && chip <= 3276.7f)
    lpp16(1, 0x67, static_cast<uint16_t>(static_cast<int16_t>(std::lround(chip * 10))));
  if (telemetry_temperature_ && telemetry_temperature_->has_state()) {
    const float v = telemetry_temperature_->state;
    if (std::isfinite(v) && v >= -3276.8f && v <= 3276.7f) lpp16(2, 0x67, static_cast<uint16_t>(static_cast<int16_t>(std::lround(v * 10))));
  }
  if (telemetry_humidity_ && telemetry_humidity_->has_state()) {
    const float v = telemetry_humidity_->state;
    if (std::isfinite(v) && v >= 0 && v <= 100 && pos + 3 <= cap) { out[pos++] = 2; out[pos++] = 0x68; out[pos++] = static_cast<uint8_t>(std::lround(v * 2)); }
  }
  if (telemetry_pressure_ && telemetry_pressure_->has_state()) {
    const float v = telemetry_pressure_->state;
    if (std::isfinite(v) && v >= 0 && v <= 6553.5f) lpp16(2, 0x73, static_cast<uint16_t>(std::lround(v * 10)));
  }
  return pos;
}

void MeshCoreComponent::tcp_channel_fingerprint_(const ChannelDetails &ch, uint8_t *dest) const {
  mesh::Utils::sha256(dest, 8, ch.channel.secret, 16, reinterpret_cast<const uint8_t *>(ch.name), strlen(ch.name));
}

void MeshCoreComponent::tcp_messages_changed_() {
  if (!tcp_persist_messages_) return;
  if (!tcp_messages_dirty_) tcp_messages_dirty_ms_ = millis();
  tcp_messages_dirty_ = true;
}

// One shared bounded inbox. Keep direct traffic ahead of public chat.
bool MeshCoreComponent::tcp_inbox_make_room_(bool direct) {
  if (tcp_inbox_.size() + tcp_direct_inbox_.size() < TCP_INBOX_LIMIT) return true;
  if (!tcp_inbox_.empty()) {
    tcp_inbox_.erase(tcp_inbox_.begin());
    return true;
  }
  if (!direct) return false;
  tcp_direct_inbox_.erase(tcp_direct_inbox_.begin());
  return true;
}

void MeshCoreComponent::tcp_restore_message_(const StoredMessage &m) {
  if (!memchr(m.text, 0, sizeof(m.text)) || !m.text[0] || !valid_chat_text(m.text)) return;
  if (m.direct == 1) {
    if (tcp_find_contact_(m.identity, 32) < 0 || strlen(m.text) > 158 || m.type != TXT_TYPE_PLAIN) return;
    if (!tcp_inbox_make_room_(true)) return;
    TcpDirect msg{}; memcpy(msg.key, m.identity, 32); msg.path = m.path; msg.type = m.type; msg.snr = m.snr; msg.timestamp = m.timestamp; msg.text = m.text;
    tcp_direct_inbox_.push_back(std::move(msg));
  } else if (m.direct == 0) {
    const auto *ch = tcp_channel_at_(m.channel);
    uint8_t fingerprint[8]; if (!ch) return;
    tcp_channel_fingerprint_(*ch, fingerprint);
    if (memcmp(fingerprint, m.identity, 8) != 0 || !tcp_inbox_make_room_(false)) return;
    tcp_inbox_.push_back(TcpChat{m.channel, m.path, m.snr, m.timestamp, m.text});
  }
}

void MeshCoreComponent::tcp_load_messages_() {
  if (!tcp_persist_messages_) return;
  // Compact v3 NVS blob: version/count, then fixed metadata + NUL-terminated text.
  // Use native NVS variable-length blobs rather than a fixed 26 KB preference.
  const std::string key = std::to_string(fnv1_hash("meshcore.tcp.inbox.v3." + storage_id()));
  constexpr size_t meta = offsetof(StoredMessage, text);
  nvs_handle_t handle;
  esp_err_t err = nvs_open("meshcore", NVS_READONLY, &handle);
  if (err == ESP_OK) {
    size_t len = 0;
    err = nvs_get_blob(handle, key.c_str(), nullptr, &len);
    if (err == ESP_OK) {
      if (len < 8 || len > 8 + TCP_INBOX_LIMIT * (meta + sizeof(StoredMessage::text))) {
        nvs_close(handle);
        ESP_LOGW(TAG, "Invalid TCP inbox snapshot size");
        return;
      }
      std::vector<uint8_t> data(len);
      err = nvs_get_blob(handle, key.c_str(), data.data(), &len);
      nvs_close(handle);
      if (err != ESP_OK || len != data.size()) { ESP_LOGW(TAG, "TCP inbox read failed (%d)", (int) err); return; }
      uint32_t version, count;
      memcpy(&version, data.data(), 4); memcpy(&count, data.data() + 4, 4);
      if (version != 3 || count > TCP_INBOX_LIMIT) { ESP_LOGW(TAG, "Invalid TCP inbox snapshot header"); return; }
      // Validate the entire record stream before restoring any entries.
      size_t pos = 8;
      for (uint32_t i = 0; i < count; ++i) {
        if (len - pos <= meta) { ESP_LOGW(TAG, "Truncated TCP inbox snapshot"); return; }
        pos += meta;
        const auto *nul = static_cast<const uint8_t *>(memchr(data.data() + pos, 0, std::min<size_t>(161, len - pos)));
        if (!nul) { ESP_LOGW(TAG, "Invalid TCP inbox text length"); return; }
        pos = static_cast<size_t>(nul - data.data()) + 1;
      }
      if (pos != len) { ESP_LOGW(TAG, "Invalid TCP inbox trailing data"); return; }
      pos = 8;
      for (uint32_t i = 0; i < count; ++i) {
        StoredMessage m{};
        memcpy(&m, data.data() + pos, meta); pos += meta;
        const size_t n = strlen(reinterpret_cast<const char *>(data.data() + pos)) + 1;
        memcpy(m.text, data.data() + pos, n); pos += n;
        tcp_restore_message_(m);
      }
      ESP_LOGI(TAG, "TCP inbox restored: %u messages", (unsigned) (tcp_inbox_.size() + tcp_direct_inbox_.size()));
      return;
    }
    nvs_close(handle);
  }
  if (err != ESP_ERR_NVS_NOT_FOUND) { ESP_LOGW(TAG, "TCP inbox open/read failed (%d)", (int) err); return; }

  // First boot after upgrade: import the old fixed-size preference, without
  // deleting it. A valid v3 snapshot (including an empty one) always wins.
  auto legacy = global_preferences->make_preference<StoredMessages>(fnv1_hash("meshcore.tcp.inbox.v2." + storage_id()));
  std::unique_ptr<StoredMessages> rec(new StoredMessages{});
  if (!legacy.load(rec.get()) || rec->version != 1 || rec->count > 16) return;
  for (size_t i = 0; i < rec->count; ++i) tcp_restore_message_(rec->messages[i]);
  tcp_messages_changed_();
  ESP_LOGI(TAG, "TCP inbox migrated: %u messages", (unsigned) (tcp_inbox_.size() + tcp_direct_inbox_.size()));
}

void MeshCoreComponent::tcp_save_messages_() {
  CrashScope trace(CrashStage::SaveInbox, 0);
  if (!tcp_persist_messages_) return;
  const std::string key = std::to_string(fnv1_hash("meshcore.tcp.inbox.v3." + storage_id()));
  constexpr size_t meta = offsetof(StoredMessage, text);
  // Direct messages first, then channel messages, preserving FIFO order
  // within each class. CLI responses are never saved.
  std::vector<uint8_t> data;
  data.reserve(8 + (tcp_inbox_.size() + tcp_direct_inbox_.size()) * (meta + 161));
  data.resize(8, 0);
  uint32_t version = 3, count = 0;
  memcpy(data.data(), &version, 4);
  // Record boundaries let us retry smaller snapshots on old/full NVS.
  std::vector<size_t> ends;
  auto append = [&](const StoredMessage &m, size_t n) {
    const auto *p = reinterpret_cast<const uint8_t *>(&m);
    data.insert(data.end(), p, p + meta);
    const auto *t = reinterpret_cast<const uint8_t *>(m.text);
    data.insert(data.end(), t, t + n + 1);
    ends.push_back(data.size()); ++count;
  };
  for (const auto &msg : tcp_direct_inbox_) {
    if (msg.type != TXT_TYPE_PLAIN || msg.text.empty() || msg.text.size() > 158) continue;
    StoredMessage m{};
    m.direct = 1; m.path = msg.path; m.type = msg.type; m.snr = msg.snr; m.timestamp = msg.timestamp;
    memcpy(m.identity, msg.key, 32); memcpy(m.text, msg.text.data(), msg.text.size());
    append(m, msg.text.size());
  }
  for (const auto &msg : tcp_inbox_) {
    const auto *ch = tcp_channel_at_(msg.channel);
    if (!ch || msg.text.empty() || msg.text.size() > 160) continue;
    StoredMessage m{};
    m.channel = msg.channel; m.path = msg.path; m.snr = msg.snr; m.timestamp = msg.timestamp;
    tcp_channel_fingerprint_(*ch, m.identity); memcpy(m.text, msg.text.data(), msg.text.size());
    append(m, msg.text.size());
  }
  const uint32_t wanted = count;
  nvs_handle_t handle;
  esp_err_t err = nvs_open("meshcore", NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    // Do not change the partition table or erase existing NVS data. On
    // old/full partitions retain as many prioritized messages as fit.
    for (;;) {
      memcpy(data.data() + 4, &count, 4);
      err = nvs_set_blob(handle, key.c_str(), data.data(), data.size());
      if (err == ESP_OK) { err = nvs_commit(handle); break; }
      if ((err != ESP_ERR_NVS_NOT_ENOUGH_SPACE && err != ESP_ERR_NVS_VALUE_TOO_LONG) || count == 0) break;
      // Reduce in batches to bound flash attempts on undersized partitions.
      // Drop oldest channel entries first, then oldest direct entries.
      const uint32_t trim = count <= 4 ? 1 : std::max<uint32_t>(4, count / 4);
      for (uint32_t j = 0; j < trim; ++j) {
        size_t drop = 0;
        for (size_t i = 0; i < count; ++i) {
          const size_t begin = i == 0 ? 8 : ends[i - 1];
          if (data[begin] == 0) { drop = i; break; }
        }
        const size_t begin = drop == 0 ? 8 : ends[drop - 1];
        const size_t bytes = ends[drop] - begin;
        data.erase(data.begin() + begin, data.begin() + ends[drop]);
        ends.erase(ends.begin() + drop);
        for (size_t i = drop; i < ends.size(); ++i) ends[i] -= bytes;
        --count;
      }
    }
    nvs_close(handle);
  }
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "TCP inbox persistence failed (%d); RAM inbox retained, retry in 60 s", (int) err);
    tcp_messages_retry_ = true;
    tcp_messages_dirty_ms_ = millis();
    return;
  }
  if (count != wanted) ESP_LOGW(TAG, "TCP inbox flash space limited: saved %u/%u; remaining messages stay in RAM", (unsigned) count, (unsigned) wanted);
  else if (count) ESP_LOGI(TAG, "TCP inbox persisted: %u messages (%u bytes)", (unsigned) count, (unsigned) data.size());
  tcp_messages_dirty_ = false;
  tcp_messages_retry_ = false;
}


bool MeshCoreComponent::tcp_load_contacts_() {
  contact_prefs_store_ = global_preferences->make_preference<ContactPrefs>(fnv1_hash("meshcore.tcp.contactprefs.v1." + storage_id()));
  ContactPrefs prefs{};
  if (contact_prefs_store_.load(&prefs) && prefs.version == 1 && prefs.manual <= 1 && prefs.max_hops <= 64 && !(prefs.flags & 0xe0))
    contact_prefs_ = prefs;
  auto restore = [&](const TcpContact &ct) {
    if (tcp_contacts_.size() >= TCP_CONTACT_LIMIT || ct.type < 1 || ct.type > 4 ||
        !memchr(ct.name, 0, sizeof(ct.name)) || !contact_safety::valid_text(ct.name, strnlen(ct.name, sizeof(ct.name))) ||
        (ct.path_len != 0xff && !mesh::Packet::isValidPathLen(ct.path_len))) return;
    if (tcp_find_contact_(ct.key, 32) < 0) tcp_contacts_.push_back(ct);
  };
  const std::string key = std::to_string(fnv1_hash("meshcore.tcp.contacts.v2." + storage_id()));
  nvs_handle_t handle;
  esp_err_t err = nvs_open("meshcore", NVS_READONLY, &handle);
  if (err == ESP_OK) {
    size_t len = 0;
    err = nvs_get_blob(handle, key.c_str(), nullptr, &len);
    if (err == ESP_OK) {
      if (len < 8 || len > 8 + TCP_CONTACT_LIMIT * 147) { nvs_close(handle); ESP_LOGW(TAG, "Invalid contacts snapshot size"); return false; }
      std::unique_ptr<uint8_t[]> data(new (std::nothrow) uint8_t[len]);
      if (!data) { nvs_close(handle); ESP_LOGE(TAG, "Contact snapshot allocation failed; NVS retained"); return false; }
      const size_t expected = len;
      err = nvs_get_blob(handle, key.c_str(), data.get(), &len);
      nvs_close(handle);
      if (err != ESP_OK || len != expected) { ESP_LOGW(TAG, "Contacts read failed"); return false; }
      uint32_t version, count; memcpy(&version, data.get(), 4); memcpy(&count, data.get()+4, 4);
      if (version != 2 || count > TCP_CONTACT_LIMIT) { ESP_LOGW(TAG, "Invalid contacts header"); return false; }
      size_t pos = 8;
      // Validate the entire snapshot before applying it, without a second table.
      for (unsigned pass = 0; pass < 2; ++pass) {
        pos = 8;
        for (uint32_t i = 0; i < count; ++i) {
          if (len - pos < 52) { ESP_LOGW(TAG, "Truncated contacts snapshot"); return false; }
          TcpContact ct{};
          memcpy(ct.key, data.get()+pos, 32); pos += 32;
          ct.type = data[pos++]; ct.flags = data[pos++]; ct.path_len = data[pos++];
          const size_t namesz = data[pos++];
          memcpy(&ct.advert_ts, data.get()+pos, 4); pos += 4;
          memcpy(&ct.lastmod, data.get()+pos, 4); pos += 4;
          memcpy(&ct.lat, data.get()+pos, 4); pos += 4;
          memcpy(&ct.lon, data.get()+pos, 4); pos += 4;
          if (ct.path_len != 0xff && !mesh::Packet::isValidPathLen(ct.path_len)) return false;
          const size_t pathsz = ct.path_len == 0xff ? 0 : (ct.path_len & 63U) * ((ct.path_len >> 6) + 1U);
          if (namesz > 31 || pathsz > MAX_PATH_SIZE || namesz + pathsz > len-pos) return false;
          memcpy(ct.name, data.get()+pos, namesz); pos += namesz;
          memcpy(ct.path, data.get()+pos, pathsz); pos += pathsz;
          if (pass) restore(ct);
        }
        if (pos != len) return false;
      }
      ESP_LOGI(TAG, "Contacts restored: %u", (unsigned)tcp_contacts_.size());
      return true;
    }
    nvs_close(handle);
  }
  if (err != ESP_ERR_NVS_NOT_FOUND) { ESP_LOGW(TAG, "Contacts open failed (%d)", (int)err); return false; }
  auto legacy = global_preferences->make_preference<StoredContacts>(fnv1_hash("meshcore.tcp.contacts.v1." + storage_id()));
  std::unique_ptr<StoredContacts> rec(new (std::nothrow) StoredContacts{});
  if (!rec) { ESP_LOGE(TAG, "Legacy contact allocation failed; NVS retained"); return false; }
  if (!legacy.load(rec.get())) return true;
  if (rec->version != 1 || rec->count > 32) return false;
  for (size_t i = 0; i < rec->count; ++i) restore(rec->contacts[i]);
  tcp_contacts_changed_();
  ESP_LOGI(TAG, "Migrated %u old contacts", (unsigned)tcp_contacts_.size());
  return true;
}

bool MeshCoreComponent::tcp_save_contact_prefs_() {
  return contact_prefs_store_.save(&contact_prefs_) && global_preferences->sync();
}

void MeshCoreComponent::tcp_contacts_changed_() {
  if (!tcp_contacts_dirty_) tcp_contacts_dirty_ms_ = millis();
  tcp_contacts_dirty_ = true;
}

void MeshCoreComponent::tcp_save_contacts_() {
  CrashScope trace(CrashStage::SaveContacts, 0);
  if (tcp_allowed_client_.empty()) return;
  const std::string key = std::to_string(fnv1_hash("meshcore.tcp.contacts.v2." + storage_id()));
  // Put favourites first, then newest contacts.
  std::array<const TcpContact *, TCP_CONTACT_LIMIT> ordered{};
  size_t ordered_count = 0;
  for (const auto &ct : tcp_contacts_) ordered[ordered_count++] = &ct;
  auto protected_contact = [&](const TcpContact *ct) {
    if (ct->flags & 1) return true;
    return std::any_of(tcp_direct_inbox_.begin(), tcp_direct_inbox_.end(),
      [&](const TcpDirect &msg){ return memcmp(msg.key, ct->key, 32) == 0; });
  };
  std::sort(ordered.begin(), ordered.begin()+ordered_count, [&](const TcpContact *a, const TcpContact *b) {
    const bool pa = protected_contact(a), pb = protected_contact(b);
    if (pa != pb) return pa;
    return a->lastmod > b->lastmod;
  });
  size_t need = 8;
  for (size_t i = 0; i < ordered_count; ++i) {
    const auto *ct = ordered[i];
    need += 52 + strnlen(ct->name,31) +
        (ct->path_len == 0xff ? 0 : (ct->path_len & 63U) * ((ct->path_len >> 6) + 1U));
  }
  std::unique_ptr<uint8_t[]> data(new (std::nothrow) uint8_t[need]{});
  if (!data) {
    ESP_LOGW(TAG, "Contact snapshot allocation failed; RAM/NVS retained, retry in 30 s");
    tcp_contacts_dirty_ms_ = millis(); return;
  }
  size_t pos = 8;
  uint32_t version = 2, count = 0;
  memcpy(data.get(), &version, 4);
  std::array<size_t, TCP_CONTACT_LIMIT> ends{};
  auto append = [&](const void *ptr, size_t n) {
    const auto *p = static_cast<const uint8_t *>(ptr);
    memcpy(data.get()+pos, p, n); pos += n;
  };
  for (size_t i = 0; i < ordered_count; ++i) {
    const auto *ct = ordered[i];
    const size_t namesz = strnlen(ct->name,31);
    const size_t pathsz = ct->path_len == 0xff ? 0 : (ct->path_len & 63U) * ((ct->path_len >> 6) + 1U);
    if (pathsz > MAX_PATH_SIZE) continue;
    append(ct->key,32); data[pos++] = ct->type; data[pos++] = ct->flags;
    data[pos++] = ct->path_len; data[pos++] = static_cast<uint8_t>(namesz);
    append(&ct->advert_ts,4); append(&ct->lastmod,4); append(&ct->lat,4); append(&ct->lon,4);
    append(ct->name,namesz); append(ct->path,pathsz);
    ends[count++] = pos;
  }
  const uint32_t wanted = count;
  nvs_handle_t handle;
  esp_err_t err = nvs_open("meshcore", NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    for (;;) {
      memcpy(data.get()+4,&count,4);
      err = nvs_set_blob(handle,key.c_str(),data.get(),pos);
      if (err == ESP_OK) { err = nvs_commit(handle); break; }
      if ((err != ESP_ERR_NVS_NOT_ENOUGH_SPACE && err != ESP_ERR_NVS_VALUE_TOO_LONG) || count == 0) break;
      // Do not deliberately truncate saved favourites.
      const uint32_t protected_count = static_cast<uint32_t>(std::count_if(ordered.begin(),ordered.begin()+ordered_count,protected_contact));
      if (count <= protected_count) break;
      const uint32_t trim = std::min<uint32_t>(count-protected_count, std::max<uint32_t>(1,count/4));
      count -= trim; pos = count ? ends[count-1] : 8;
    }
    nvs_close(handle);
  }
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Contact persistence failed (%d); RAM retained", (int)err);
    tcp_contacts_dirty_ms_ = millis(); return;
  }
  if (count != wanted) ESP_LOGW(TAG, "Contact flash capacity limited: saved %u/%u; remaining in RAM", (unsigned)count,(unsigned)wanted);
  else ESP_LOGD(TAG, "Contacts persisted: %u", (unsigned)count);
  tcp_contacts_dirty_ = false;
}

bool MeshCoreComponent::tcp_contact_room_() {
  if (tcp_contacts_.size() < TCP_CONTACT_LIMIT) return true;
  if (contact_cache_only_ || !(contact_prefs_.flags & 1) || tcp_contact_sync_active_) return false;
  auto victim = tcp_contacts_.end();
  for (auto it = tcp_contacts_.begin(); it != tcp_contacts_.end(); ++it) {
    if (it->flags & 1) continue; // favourite
    if (tcp_remote_.command && millis() - tcp_remote_.started < 120000U && memcmp(it->key,tcp_remote_.key,32)==0) continue;
    bool pending = std::any_of(tcp_direct_inbox_.begin(),tcp_direct_inbox_.end(),
      [&](const TcpDirect &m){return memcmp(m.key,it->key,32)==0;});
    if (pending) continue;
    if (victim == tcp_contacts_.end() || it->lastmod < victim->lastmod) victim=it;
  }
  if (victim == tcp_contacts_.end()) return false;
  uint8_t out[33]{0x8f}; memcpy(out+1,victim->key,32);
  tcp_contacts_.erase(victim);
  if (tcp_started_) tcp_frame_(out,sizeof(out));
  tcp_contacts_changed_();
  return true;
}

void MeshCoreComponent::tcp_pump_contacts_() {
  if (!tcp_contact_sync_active_ || tcp_client_ < 0) return;
  // Keep the bulk contact stream well below the live-RX backlog cutoff.
  for (int i=0; i<4 && tcp_tx_size_<768 && tcp_contact_sync_pos_<tcp_contact_sync_.size(); ++i) {
    const size_t idx = tcp_contact_sync_[tcp_contact_sync_pos_];
    if (idx >= tcp_contacts_.size()) { tcp_close_client_(); return; }
    tcp_contact_frame_(3,tcp_contacts_[idx]);
    if (tcp_client_<0) return;
    ++tcp_contact_sync_pos_;
  }
  if (tcp_contact_sync_pos_ == tcp_contact_sync_.size() && tcp_tx_size_<768) {
    uint8_t out[5]{4}; memcpy(out+1,&tcp_contact_sync_latest_,4);
    tcp_frame_(out,sizeof(out));
    tcp_contact_sync_active_=false;
    tcp_contact_sync_.clear();
  }
}

int MeshCoreComponent::tcp_find_contact_(const uint8_t *key, size_t len) const {
  int found = -1;
  for (size_t i = 0; i < tcp_contacts_.size(); ++i) {
    if (memcmp(tcp_contacts_[i].key, key, len) != 0) continue;
    if (found >= 0) return -1; // reject ambiguous prefixes
    found = static_cast<int>(i);
  }
  return found;
}

void MeshCoreComponent::tcp_contact_frame_(uint8_t code, const TcpContact &ct) {
  uint8_t out[36 + MAX_PATH_SIZE + 48]{};
  out[0] = code; memcpy(out + 1, ct.key, 32);
  out[33] = ct.type; out[34] = ct.flags; out[35] = ct.path_len;
  memcpy(out + 36, ct.path, MAX_PATH_SIZE);
  size_t p = 36 + MAX_PATH_SIZE;
  memcpy(out + p, ct.name, 32); p += 32;
  memcpy(out + p, &ct.advert_ts, 4); p += 4;
  memcpy(out + p, &ct.lat, 4); p += 4;
  memcpy(out + p, &ct.lon, 4); p += 4;
  memcpy(out + p, &ct.lastmod, 4); p += 4;
  tcp_frame_(out, p);
}

void MeshCoreComponent::tcp_note_advert_path_(const mesh::Identity &id, const mesh::Packet *packet) {
  CrashScope trace(CrashStage::AdvertPath, 0);
  if (tcp_allowed_client_.empty() || !mesh::Packet::isValidPathLen(packet->path_len)) return;
  const uint32_t now = millis();
  auto it = std::find_if(tcp_advert_paths_.begin(), tcp_advert_paths_.end(),
      [&](const TcpAdvertPath &p) { return memcmp(p.key, id.pub_key, 32) == 0; });
  if (it == tcp_advert_paths_.end()) {
    if (tcp_advert_paths_.size() < TCP_CONTACT_LIMIT) {
      if (!tcp_advert_paths_.emplace_back()) return;
      it = tcp_advert_paths_.end() - 1;
    } else {
      it = std::max_element(tcp_advert_paths_.begin(), tcp_advert_paths_.end(),
        [now](const TcpAdvertPath &x, const TcpAdvertPath &y) { return now - x.seen_ms < now - y.seen_ms; });
    }
  }
  memcpy(it->key, id.pub_key, 32);
  it->path_len = mesh::Packet::copyPath(it->path, packet->path, packet->path_len);
  it->received = rtc_clock_.getCurrentTime();
  it->seen_ms = now;
}

void MeshCoreComponent::tcp_note_contact_(const mesh::Identity &id, uint8_t type, const char *name, uint32_t ts, int32_t lat, int32_t lon, uint8_t hops) {
  CrashScope trace(CrashStage::ContactUpdate, type);
  if (tcp_allowed_client_.empty() || type < 1 || type > 4) return;
  CrashScope validate(CrashStage::ContactValidate, type);
  if (!name) return;
  const size_t n = strnlen(name, 32);
  if (!n || n > 31 || !contact_safety::valid_text(name, n)) return;
  int idx = tcp_find_contact_(id.pub_key, 32);
  bool fresh = idx < 0;
  if (fresh) {
    const bool auto_add = contact_safety::auto_add(contact_cache_only_, contact_prefs_.manual,
        contact_prefs_.flags, type, hops, contact_prefs_.max_hops);
    if (!auto_add || !tcp_contact_room_()) {
      TcpContact discovered{}; memcpy(discovered.key,id.pub_key,32);
      discovered.type=type; discovered.advert_ts=ts; discovered.lat=lat; discovered.lon=lon;
      memcpy(discovered.name,name,n); discovered.lastmod=rtc_clock_.getCurrentTime();
      CrashScope push(CrashStage::ContactPush, type);
      if (tcp_started_) tcp_contact_frame_(0x8a,discovered);
      return;
    }
    CrashScope insert(CrashStage::ContactInsert, type);
    if (!tcp_contacts_.emplace_back()) return;
    idx = tcp_contacts_.size() - 1;
    memcpy(tcp_contacts_[idx].key, id.pub_key, 32);
  }
  CrashScope update(CrashStage::ContactWrite, type);
  auto &ct = tcp_contacts_[idx];
  const uint32_t now = rtc_clock_.getCurrentTime();
  // A peer that has corrected a previously future-dated advert may update.
  if (!fresh && ts <= ct.advert_ts && !(trusted_clock_ && ct.advert_ts > now + 300U && ts <= now + 300U)) return;
  ct.type = type; ct.advert_ts = ts; ct.lat = lat; ct.lon = lon;
  memset(ct.name, 0, sizeof(ct.name)); memcpy(ct.name, name, n);
  ct.lastmod = rtc_clock_.getCurrentTimeUnique();
  tcp_contacts_changed_();
  CrashScope push(CrashStage::ContactPush, type);
  if (tcp_started_) tcp_contact_frame_(0x8a, ct);
}

void MeshCoreComponent::tcp_sent_(uint32_t tag, uint32_t timeout, bool flood) {
  uint8_t out[10]{6, static_cast<uint8_t>(flood)};
  memcpy(out + 2, &tag, 4); memcpy(out + 6, &timeout, 4); tcp_frame_(out, sizeof(out));
}

const TransportKey *MeshCoreComponent::tcp_effective_scope_() const {
  if (tcp_unscoped_) return nullptr;
  if (!tcp_scope_.isNull()) return &tcp_scope_;
  if (!tcp_default_scope_.isNull()) return &tcp_default_scope_;
  return nullptr;
}

void MeshCoreComponent::tcp_send_peer_packet_(mesh::Packet *packet, const TcpContact &ct) {
  if (ct.path_len != 0xff) mesh_->sendDirect(packet, ct.path, ct.path_len);
  else if (const auto *scope = tcp_effective_scope_()) {
    uint16_t codes[2]{scope->calcTransportCode(packet), 0};
    mesh_->sendFlood(packet, codes, 0U, path_hash_size_);
  } else mesh_->sendFlood(packet, uint32_t{0}, path_hash_size_);
}

void MeshCoreComponent::tcp_ack_(mesh::Packet *packet, uint32_t ack) {
  if (!ack) return;
  for (auto &pending : tcp_acks_) {
    if (pending.tag != ack || millis() - pending.started > 120000U) continue;
    uint8_t out[9]{0x82};
    uint32_t elapsed = millis() - pending.started;
    memcpy(out + 1, &ack, 4); memcpy(out + 5, &elapsed, 4);
    tcp_frame_(out, sizeof(out)); pending.tag = 0; packet->markDoNotRetransmit(); break;
  }
}

bool MeshCoreComponent::tcp_peer_path_(mesh::Packet *packet, int index, const uint8_t *secret, uint8_t *path, uint8_t path_len, uint8_t extra_type, uint8_t *extra, size_t extra_len) {
  if (index < 0 || static_cast<size_t>(index) >= tcp_contacts_.size()) return false;
  auto &ct = tcp_contacts_[index];
  if (extra_type == PAYLOAD_TYPE_RESPONSE && extra_len > 4 && tcp_remote_.command == 52 &&
      millis() - tcp_remote_.started < 120000U && memcmp(tcp_remote_.key, ct.key, 32) == 0) {
    uint32_t tag; memcpy(&tag, extra, 4);
    if (tag == tcp_remote_.tag) {
      tcp_remote_.command = 0;
      if (!mesh::Packet::isValidPathLen(path_len) || !mesh::Packet::isValidPathLen(packet->path_len)) return false;
      uint8_t out[10 + 2 * MAX_PATH_SIZE]{0x8d, 0};
      memcpy(out + 2, ct.key, 6);
      size_t n = 8; out[n++] = path_len;
      n += mesh::Packet::writePath(out + n, path, path_len);
      out[n++] = packet->path_len;
      n += mesh::Packet::writePath(out + n, packet->path, packet->path_len);
      tcp_frame_(out, n);
      return false; // same as upstream: no automatic reciprocal path or route overwrite
    }
  }
  ct.path_len = mesh::Packet::copyPath(ct.path, path, path_len);
  ct.lastmod = rtc_clock_.getCurrentTimeUnique(); tcp_contacts_changed_();
  uint8_t out[33]{0x81}; memcpy(out + 1, ct.key, 32); tcp_frame_(out, sizeof(out));
  if (extra_type == PAYLOAD_TYPE_ACK && extra_len >= 4) {
    uint32_t ack; memcpy(&ack, extra, 4); tcp_ack_(packet, ack);
  } else if (extra_type == PAYLOAD_TYPE_RESPONSE)
    tcp_peer_data_(packet, index, secret, PAYLOAD_TYPE_RESPONSE, extra, extra_len);
  return true;
}

bool MeshCoreComponent::tcp_guest_response_(const uint8_t *key, uint8_t type, const uint8_t *data, size_t len) {
  if (type != PAYLOAD_TYPE_RESPONSE || len < 5 || !tcp_started_) return false;
  uint32_t tag; memcpy(&tag, data, 4);
  const uint32_t now = millis();
  auto it = std::find_if(tcp_guests_.begin(), tcp_guests_.end(), [&](const PendingGuest &p) {
    return p.tag == tag && now - p.started < 60000U && memcmp(p.key, key, 32) == 0;
  });
  if (it == tcp_guests_.end()) return false;
  ESP_LOGI(TAG, "Guest response peer=%02x%02x%02x tag=%u len=%u",key[0],key[1],key[2],(unsigned)tag,(unsigned)len);
  uint8_t out[176]{0x8c, 0}; // upstream binary response
  memcpy(out + 2, &tag, 4);
  const size_t n = std::min<size_t>(len - 4, sizeof(out) - 6);
  memcpy(out + 6, data + 4, n);
  tcp_frame_(out, 6 + n);
  // tcp_frame_ may close the socket and clear pending guest requests.
  if (tcp_started_) tcp_guests_.erase(it);
  return true;
}

void MeshCoreComponent::tcp_peer_data_(mesh::Packet *packet, int index, const uint8_t *secret, uint8_t type, const uint8_t *data, size_t len) {
  if (index < 0 || static_cast<size_t>(index) >= tcp_contacts_.size() || len < 5) return;
  auto &ct = tcp_contacts_[index];
  if (tcp_guest_response_(ct.key, type, data, len)) return;
  uint32_t ts; memcpy(&ts, data, 4);
  if (type == PAYLOAD_TYPE_RESPONSE && tcp_remote_.command && millis() - tcp_remote_.started < 120000U &&
      memcmp(tcp_remote_.key, ct.key, 32) == 0) {
    uint8_t out[176]{}; memcpy(out + 2, ct.key, 6);
    if (tcp_remote_.command == 26) {
      if (len >= 13 && data[4] == 0) {
        out[0] = 0x85; out[1] = data[6]; memcpy(out + 8, &ts, 4); out[12] = data[7]; out[13] = data[12];
        tcp_frame_(out, 14);
      } else if (len >= 6 && data[4] == 'O' && data[5] == 'K') {
        out[0] = 0x85; tcp_frame_(out, 8);
      } else { out[0] = 0x86; tcp_frame_(out, 8); }
    } else if (tcp_remote_.command == 27 && ts == tcp_remote_.tag) {
      out[0] = 0x87; size_t n = std::min<size_t>(len - 4, sizeof(out) - 8);
      memcpy(out + 8, data + 4, n); tcp_frame_(out, n + 8);
    } else return;
    tcp_remote_.command = 0; return;
  }
  if (type != PAYLOAD_TYPE_TXT_MSG) return;
  uint8_t flags = data[4] >> 2;
  if (flags != TXT_TYPE_PLAIN && flags != TXT_TYPE_CLI_DATA) return;
  size_t n = strnlen(reinterpret_cast<const char *>(data + 5), len - 5);
  std::string msg(reinterpret_cast<const char *>(data + 5), n);
  if (msg.empty() || n > 158 || !valid_chat_text(msg)) return;
  if (!tcp_inbox_make_room_(true)) return;
  TcpDirect incoming{}; memcpy(incoming.key, ct.key, 32);
  incoming.path = packet->isRouteFlood() ? packet->path_len : 0xff; incoming.type = flags;
  incoming.snr = static_cast<int8_t>(packet->getSNR() * 4); incoming.timestamp = ts; incoming.text = msg;
  tcp_direct_inbox_.push_back(std::move(incoming));
  tcp_messages_changed_();
  if (tcp_started_) { uint8_t waiting = 0x83; tcp_frame_(&waiting, 1); }
  if (flags != TXT_TYPE_PLAIN) return;
  ++rx_direct_messages_;
  uint8_t ack[6]{};
  mesh::Utils::sha256(ack, 4, data, 5 + n, ct.key, PUB_KEY_SIZE);
  if (5 + n + 1 < len) ack[4] = data[5 + n + 1];
  rng_.random(ack + 5, 1);
  mesh::Identity peer(ct.key);
  const TransportKey *scope = nullptr;
  if (packet->hasTransportCodes()) {
    for (const auto &key : region_keys_) if (key.calcTransportCode(packet) == packet->transport_codes[0]) { scope = &key; break; }
    if (!scope) return; // never leak scoped reply to unscoped flood
  }
  mesh::Packet *reply = packet->isRouteFlood()
      ? mesh_->createPathReturn(peer, secret, packet->path, packet->path_len, PAYLOAD_TYPE_ACK, ack, sizeof(ack))
      : mesh_->createAck(ack, sizeof(ack));
  if (!reply) return;
  if (!packet->isRouteFlood() && ct.path_len != 0xff)
    mesh_->sendDirect(reply, ct.path, ct.path_len, 200);
  else if (scope) { uint16_t codes[2]{scope->calcTransportCode(reply), 0}; mesh_->sendFlood(reply, codes, 200, path_hash_size_); }
  else mesh_->sendFlood(reply, 200, path_hash_size_);
}


void MeshCoreComponent::tcp_command_(const uint8_t *data, size_t len) {
  if (!data || !len) return;
  CrashScope trace(CrashStage::TcpCommand, data[0]);
  if (crash_record_ready) { crash_crumb.cmd = data[0]; crash_crumb.cmd_ms = millis(); }
  uint8_t out[176]{};
  ESP_LOGD(TAG, "TCP companion command: 0x%02x (%u bytes)", (unsigned) data[0], (unsigned) len);
  auto err = [&](uint8_t code) {
    ESP_LOGW(TAG, "TCP companion command 0x%02x rejected (error %u)", (unsigned) data[0], (unsigned) code);
    uint8_t e[2]{1, code}; tcp_frame_(e, 2);
  };
  auto ok = [&]() { const uint8_t b = 0; tcp_frame_(&b, 1); };
  auto put32 = [&](size_t pos, uint32_t v) { memcpy(out + pos, &v, 4); };
  if (data[0] == 22 && len >= 2) {
    tcp_app_version_ = data[1];
    out[0] = 13; out[1] = 8; // restore proven app negotiation; only partial v13 commands implemented
    out[2] = TCP_CONTACT_LIMIT / 2; out[3] = tcp_slot_count_(); // include empty slots and reserved Public slot
    memcpy(out + 8, "29 Nov 2026", 11);
    memcpy(out + 20, "ESPHome MeshCore", 16);
    memcpy(out + 60, "TCP experimental", 16);
    tcp_frame_(out, 80); // exact layout from last known working live-path build
    return;
  }
  if (data[0] == 1 && len >= 8) {
    tcp_started_ = true;
    out[0] = 5; out[1] = ADV_TYPE_CHAT; // host interface persona; RF adverts retain repeater role
    out[2] = LORA_TX_POWER;
    out[3] = 22;
    memcpy(out + 4, mesh_->self_id.pub_key, PUB_KEY_SIZE);
    // Report only the explicitly configured YAML location to the allowed client.
    if (gps_valid_) {
      put32(36, static_cast<uint32_t>(static_cast<int32_t>(std::lround(gps_lat_ * 1000000.0))));
      put32(40, static_cast<uint32_t>(static_cast<int32_t>(std::lround(gps_lng_ * 1000000.0))));
    }
    out[47] = contact_cache_only_ ? 1 : contact_prefs_.manual; // upstream type-filtered auto-add
    put32(48, static_cast<uint32_t>(LORA_FREQ * 1000 + 0.5f));
    put32(52, static_cast<uint32_t>(LORA_BW * 1000 + 0.5f));
    out[56] = LORA_SF; out[57] = LORA_CR;
    const auto &display_name = node_name();
    size_t n = std::min<size_t>(display_name.size(), 31);
    memcpy(out + 58, display_name.data(), n);
    tcp_frame_(out, 58 + n);
    return;
  }
  if (!tcp_started_) { err(4); return; }
  switch (data[0]) {
    case 4: {
      uint32_t since = 0, latest = 0;
      if (len >= 5) memcpy(&since, data + 1, 4);
      out[0] = 2; put32(1, tcp_contacts_.size());
      if (!tcp_frame_(out, 5)) break;
      if (since > rtc_clock_.getCurrentTime() + 60U) since = 0;
      tcp_contact_sync_.clear(); tcp_contact_sync_pos_ = 0;
      for (size_t idx = 0; idx < tcp_contacts_.size(); ++idx) {
        const auto &contact = tcp_contacts_[idx];
        latest = std::max(latest, contact.lastmod);
        if (contact.lastmod >= since) tcp_contact_sync_.push_back(static_cast<uint16_t>(idx));
      }
      tcp_contact_sync_latest_ = latest; tcp_contact_sync_active_ = true;
      break;
    }
    case 9: { // add/update a contact using the standard companion layout
      constexpr size_t base = 36 + MAX_PATH_SIZE;
      if (len < base + 36 || len > base + 48 || mesh_->self_id.matches(data + 1)) { err(6); break; }
      uint8_t type = data[33], pathlen = data[35];
      if (type < 1 || type > 4 || (pathlen != 0xff && !mesh::Packet::isValidPathLen(pathlen))) { err(6); break; }
      const size_t name_len = strnlen(reinterpret_cast<const char *>(data + base), 32);
      const char *name = reinterpret_cast<const char *>(data + base);
      if (name_len > 31 || !contact_safety::valid_text(name, name_len)) { err(6); break; }
      int idx = tcp_find_contact_(data + 1, 32);
      if (idx < 0) {
        if (!tcp_contact_room_()) { err(3); break; }
        if (!tcp_contacts_.emplace_back()) { err(3); break; }
        idx = tcp_contacts_.size() - 1;
      }
      auto &ct = tcp_contacts_[idx];
      memcpy(ct.key, data + 1, 32); ct.type = type; ct.flags = data[34]; ct.path_len = pathlen;
      memset(ct.path, 0, sizeof(ct.path));
      if (pathlen != 0xff) mesh::Packet::copyPath(ct.path, data + 36, pathlen);
      memset(ct.name, 0, sizeof(ct.name)); memcpy(ct.name, name, name_len);
      memcpy(&ct.advert_ts, data + base + 32, 4);
      if (len >= base + 44) { memcpy(&ct.lat, data + base + 36, 4); memcpy(&ct.lon, data + base + 40, 4); }
      ct.lastmod = rtc_clock_.getCurrentTimeUnique(); tcp_contacts_changed_(); ok(); break;
    }
    case 13: case 15: case 30: {
      if (len != 33) { err(6); break; }
      int idx = tcp_find_contact_(data + 1, 32);
      if (idx < 0) { err(2); break; }
      if (data[0] == 30) { tcp_contact_frame_(3, tcp_contacts_[idx]); break; }
      if (data[0] == 13) { tcp_contacts_[idx].path_len = 0xff; tcp_contacts_[idx].lastmod = rtc_clock_.getCurrentTimeUnique(); }
      else {
        const auto &ct = tcp_contacts_[idx];
        const bool unread = std::any_of(tcp_direct_inbox_.begin(), tcp_direct_inbox_.end(),
            [&](const TcpDirect &msg) { return memcmp(msg.key, ct.key, 32) == 0; });
        if (unread || (tcp_remote_.command && millis()-tcp_remote_.started < 120000U &&
                       memcmp(ct.key, tcp_remote_.key, 32) == 0)) { err(3); break; }
        if (tcp_contact_sync_active_) { err(3); break; }
        tcp_contacts_.erase(tcp_contacts_.begin() + idx);
      }
      tcp_contacts_changed_(); ok(); break;
    }
    case 2: {
      if (len < 14 || len > 173 || (data[1] != TXT_TYPE_PLAIN && data[1] != TXT_TYPE_CLI_DATA)) { err(6); break; }
      int idx = tcp_find_contact_(data + 7, 6);
      if (idx < 0) { err(2); break; }
      const auto &ct = tcp_contacts_[idx];
      // CLI commands are sent only to explicitly selected repeater contacts.
      if (data[1] == TXT_TYPE_CLI_DATA && ct.type != ADV_TYPE_REPEATER) { err(6); break; }
      std::string msg(reinterpret_cast<const char *>(data + 13), len - 13);
      if (msg.empty() || !valid_chat_text(msg) || msg.size() > 158) { err(6); break; }
      uint32_t now = millis();
      if (tcp_last_send_ && now - tcp_last_send_ < 1000U) { err(4); break; }
      uint32_t ts; memcpy(&ts, data + 3, 4);
      if (data[1] == TXT_TYPE_CLI_DATA || !ts) ts = rtc_clock_.getCurrentTimeUnique();
      uint8_t payload[165]{};
      memcpy(payload, &ts, 4); payload[4] = (data[2] & 3) | (data[1] << 2);
      memcpy(payload + 5, msg.data(), msg.size());
      size_t n = 5 + msg.size();
      uint32_t tag = 0;
      if (data[1] == TXT_TYPE_PLAIN) {
        mesh::Utils::sha256(reinterpret_cast<uint8_t *>(&tag), 4, payload, n, mesh_->self_id.pub_key, PUB_KEY_SIZE);
        if (data[2] > 3) { payload[n++] = 0; payload[n++] = data[2]; }
      }
      mesh::Identity peer(ct.key); uint8_t secret[32]; mesh_->self_id.calcSharedSecret(secret, peer);
      auto *pkt = mesh_->createDatagram(PAYLOAD_TYPE_TXT_MSG, peer, secret, payload, n);
      memset(secret, 0, sizeof(secret));
      if (!pkt) { err(3); break; }
      if (tag) { tcp_acks_[tcp_ack_next_] = PendingAck{tag, now}; tcp_ack_next_ = (tcp_ack_next_ + 1) % 8; }
      tcp_last_send_ = now;
      const uint32_t airtime = radio_wrapper_->getEstAirtimeFor(pkt->getRawLength());
      tcp_send_peer_packet_(pkt, ct);
      tcp_sent_(tag, 1000 + airtime * 16, ct.path_len == 0xff);
      break;
    }
    case 26: case 27: {
      if (len < 33 || (data[0] == 26 && len > 48) || (data[0] == 27 && len != 33)) { err(6); break; }
      int idx = tcp_find_contact_(data + 1, 32);
      if (idx < 0 || tcp_contacts_[idx].type != ADV_TYPE_REPEATER) { err(2); break; }
      uint32_t now = millis();
      if (tcp_last_send_ && now - tcp_last_send_ < 1000U) { err(4); break; }
      const auto &ct = tcp_contacts_[idx];
      mesh::Identity peer(ct.key); uint8_t secret[32]; mesh_->self_id.calcSharedSecret(secret, peer);
      uint8_t payload[24]{}; uint32_t tag = rtc_clock_.getCurrentTimeUnique();
      memcpy(payload, &tag, 4);
      mesh::Packet *pkt = nullptr;
      if (data[0] == 26) {
        if (len > 33) memcpy(payload + 4, data + 33, len - 33);
        pkt = mesh_->createAnonDatagram(PAYLOAD_TYPE_ANON_REQ, mesh_->self_id, peer, secret, payload, 4 + len - 33);
      } else {
        payload[4] = 1; rng_.random(payload + 9, 4);
        pkt = mesh_->createDatagram(PAYLOAD_TYPE_REQ, peer, secret, payload, 13);
      }
      memset(payload, 0, sizeof(payload)); memset(secret, 0, sizeof(secret));
      if (!pkt) { err(3); break; }
      tcp_remote_.command = data[0]; tcp_remote_.tag = tag; tcp_remote_.started = now; memcpy(tcp_remote_.key, ct.key, 32);
      tcp_last_send_ = now;
      uint32_t airtime = radio_wrapper_->getEstAirtimeFor(pkt->getRawLength());
      tcp_send_peer_packet_(pkt, ct);
      uint32_t login_tag = 0; memcpy(&login_tag, ct.key, 4);
      tcp_sent_(data[0] == 26 ? login_tag : tag, 1000 + airtime * 16, ct.path_len == 0xff);
      break;
    }
    case 5:
      out[0] = 9; put32(1, rtc_clock_.getCurrentTime()); tcp_frame_(out, 5); break;
    case 6: {
      if (len < 5) { err(6); break; }
      uint32_t ts; memcpy(&ts, data + 1, 4);
      if (ts < MESH_TIME_FLOOR) { err(6); break; }
      if (!clock_from_source_) sync_trusted_clock_(ts, false);
      ok(); break;
    }
    case 8: { // Optional RAM-only display alias via the trusted TCP companion.
      if (len < 2 || len > 33) { err(6); break; }
      size_t n = len - 1;
      if (data[len - 1] == 0) --n;
      const std::string name(reinterpret_cast<const char *>(data + 1), n);
      if (name == node_name()) { ok(); break; }  // onboarding must not renew TTL
      if (!allow_temporary_name_ || n == 0 || n > 31 ||
          !contact_safety::valid_text(name.data(), n) ||
          name.find_first_of("\r\n\t") != std::string::npos) { err(6); break; }
      if (name == node_name_) {
        temporary_name_.clear();
      } else {
        temporary_name_ = name;
        temporary_name_started_ = millis();
      }
      restore_advert_pending_ = false;
      ESP_LOGI(TAG, "TCP companion updated RAM-only node display name");
      ok();
      break;
    }
    case 11: { // Onboarding may re-submit the current radio settings.
      if (len != 11 && len != 12) { err(6); break; }
      uint32_t freq, bw;
      memcpy(&freq, data + 1, 4);
      memcpy(&bw, data + 5, 4);
      const uint32_t configured_freq = static_cast<uint32_t>(LORA_FREQ * 1000 + 0.5f);
      const uint32_t configured_bw = static_cast<uint32_t>(LORA_BW * 1000 + 0.5f);
      ESP_LOGD(TAG, "TCP radio request: freq=%u kHz bw=%u Hz SF=%u CR=4/%u companion_repeat=%u",
               (unsigned) freq, (unsigned) bw, (unsigned) data[9], (unsigned) data[10],
               (unsigned) (len == 12 ? data[11] : 0));
      // The companion's repeat flag is independent of the YAML repeater role.
      // Never change the shared radio or HA forwarding state from this interface.
      if (freq == configured_freq && bw == configured_bw &&
          data[9] == LORA_SF && data[10] == LORA_CR &&
          (len == 11 || data[11] == 0)) {
        ESP_LOGI(TAG, "TCP companion confirmed YAML radio parameters; repeater unchanged");
        ok();
      } else {
        ESP_LOGW(TAG, "TCP radio request differs from YAML/companion mode; radio unchanged");
        err(6);
      }
      break;
    }
    case 12: { // Confirm existing power only.
      if (len == 2 && static_cast<int8_t>(data[1]) == LORA_TX_POWER) ok();
      else {
        ESP_LOGW(TAG, "TCP TX power request differs from YAML; radio unchanged");
        err(6);
      }
      break;
    }
    case 14: { // Confirm GPS settings, but never enable RF location sharing from onboarding.
      if (len != 9 && len != 13) { err(6); break; }
      int32_t lat, lon;
      memcpy(&lat, data + 1, 4);
      memcpy(&lon, data + 5, 4);
      if (lat < -90000000 || lat > 90000000 || lon < -180000000 || lon > 180000000) { err(6); break; }
      const int32_t configured_lat = gps_valid_ ? static_cast<int32_t>(std::lround(gps_lat_ * 1000000.0)) : 0;
      const int32_t configured_lon = gps_valid_ ? static_cast<int32_t>(std::lround(gps_lng_ * 1000000.0)) : 0;
      if (std::abs(static_cast<int64_t>(lat) - configured_lat) <= 1 &&
          std::abs(static_cast<int64_t>(lon) - configured_lon) <= 1) {
        ESP_LOGI(TAG, "TCP companion confirmed YAML GPS settings");
        ok();
      } else {
        ESP_LOGW(TAG, "TCP GPS request differs from YAML; location not changed");
        err(6);
      }
      break;
    }
    case 31: {
      if (len < 2) { err(6); break; }
      ESP_LOGD(TAG, "TCP channel slot requested: %u (slots=%u)", (unsigned) data[1],
               (unsigned) tcp_slot_count_());
      if (data[1] >= tcp_slot_count_()) {
        // Upstream uses NOT_FOUND when probing beyond the last slot.
        const uint8_t missing[2]{1, 2}; tcp_frame_(missing, 2); break;
      }
      out[0] = 18; out[1] = data[1];
      if (const auto *ch = tcp_channel_at_(data[1])) {
        memcpy(out + 2, ch->name, std::min<size_t>(strnlen(ch->name, sizeof(ch->name)), 31));
        memcpy(out + 34, ch->channel.secret, 16);
      }
      tcp_frame_(out, 50); break;
    }
    case 32: { // SET_CHANNEL: confirm YAML channels; never overwrite them.
      if (len != 50 || data[1] >= tcp_slot_count_()) { err(6); break; }
      const size_t n = strnlen(reinterpret_cast<const char *>(data + 2), 32);
      if (n > 31) { err(6); break; }
      const std::string name(reinterpret_cast<const char *>(data + 2), n);
      if (!valid_chat_text(name)) { err(6); break; }
      const uint8_t *key = data + 34;
      const uint8_t zeros[16]{};
      const uint8_t public_key[16]{0x8b,0x33,0x87,0xe9,0xc5,0xcd,0xea,0x6a,0xc9,0xe5,0xed,0xba,0xa1,0x15,0xcd,0x72};
      const auto *ch = tcp_channel_at_(data[1]);
      const bool zero_key = memcmp(key, zeros, sizeof(zeros)) == 0;
      const bool public_request = name == "Public" && (zero_key || memcmp(key, public_key, sizeof(public_key)) == 0);
      ESP_LOGD(TAG, "TCP channel confirmation: slot=%u kind=%s", (unsigned) data[1],
               name.empty() ? "empty" : public_request ? "Public" : "other");
      if (!ch && name.empty() && zero_key) { ok(); break; }
      if (ch && name == ch->name &&
          (memcmp(key, ch->channel.secret, 16) == 0 ||
           (public_request && memcmp(ch->channel.secret, public_key, 16) == 0))) {
        ESP_LOGI(TAG, "TCP companion confirmed existing channel slot %u", (unsigned) data[1]);
        ok(); break;
      }
      if (!name.empty() && ((data[1] == 0 && !public_request) || (zero_key && !public_request))) { err(6); break; }
      if (tcp_save_channel_(data[1], name, public_request ? public_key : key)) {
        ESP_LOGI(TAG, "TCP companion updated app-owned channel slot %u", (unsigned) data[1]);
        ok();
      } else {
        ESP_LOGW(TAG, "TCP channel change rejected (YAML-owned, disabled, duplicate or storage error)");
        err(6);
      }
      break;
    }
    case 38: { // SET_OTHER_PARAMS: contact mode only, RF/telemetry policy unchanged
      if (len < 2 || len > 5 || data[1] > 1) { err(6); break; }
      const auto prev = contact_prefs_;
      contact_prefs_.manual = data[1];
      if (!tcp_save_contact_prefs_()) { contact_prefs_=prev; err(5); } else ok();
      break;
    }
    case 39: { // Local telemetry request, upstream CayenneLPP response.
      if (len != 4) { err(2); break; }
      out[0] = 0x8b;
      memcpy(out + 2, mesh_->self_id.pub_key, 6);
      size_t pos = 8;
      pos += make_telemetry_(out + pos, sizeof(out) - pos);
      tcp_frame_(out, pos);
      break;
    }
    case 3: {
      if (len < 8 || data[1] != TXT_TYPE_PLAIN) { err(6); break; }
      const auto *ch = tcp_channel_at_(data[2]);
      if (!ch) { err(2); break; }
      uint32_t ts; memcpy(&ts, data + 3, 4);
      uint32_t now = millis();
      if (tcp_last_send_ && now - tcp_last_send_ < 1000U) { err(4); break; }
      std::string msg(reinterpret_cast<const char *>(data + 7), len - 7);
      if (send_text_message(ch->name, msg, ts, tcp_effective_scope_())) { tcp_last_send_ = now; ok(); }
      else err(6);
      break;
    }
    case 7: {
      uint32_t now = millis();
      if (tcp_last_send_ && now - tcp_last_send_ < 1000U) { err(4); break; }
      if (send_self_advert_(len >= 2 && data[1] == 1)) { tcp_last_send_ = now; ok(); }
      else err(3);
      break;
    }
    case 10: {
      if (!tcp_direct_inbox_.empty()) {
        const auto &msg = tcp_direct_inbox_.front();
        size_t pos = 0;
        out[pos++] = tcp_app_version_ >= 3 ? 16 : 7;
        if (tcp_app_version_ >= 3) { out[pos++] = static_cast<uint8_t>(msg.snr); pos += 2; }
        memcpy(out + pos, msg.key, 6); pos += 6;
        out[pos++] = msg.path; out[pos++] = msg.type;
        put32(pos, msg.timestamp); pos += 4;
        memcpy(out + pos, msg.text.data(), msg.text.size());
        if (tcp_frame_(out, pos + msg.text.size())) { tcp_direct_inbox_.erase(tcp_direct_inbox_.begin()); tcp_messages_changed_(); }
        break;
      }
      if (tcp_inbox_.empty()) { out[0] = 10; tcp_frame_(out, 1); break; }
      const auto &msg = tcp_inbox_.front();
      size_t pos = 0;
      out[pos++] = tcp_app_version_ >= 3 ? 17 : 8;
      if (tcp_app_version_ >= 3) { out[pos++] = static_cast<uint8_t>(msg.snr); pos += 2; }
      out[pos++] = msg.channel; out[pos++] = msg.path; out[pos++] = TXT_TYPE_PLAIN;
      put32(pos, msg.timestamp); pos += 4;
      memcpy(out + pos, msg.text.data(), msg.text.size());
      if (tcp_frame_(out, pos + msg.text.size())) { tcp_inbox_.erase(tcp_inbox_.begin()); tcp_messages_changed_(); }
      break;
    }
    case 20: {
      out[0] = 12;
      uint16_t mv = board_.getBattMilliVolts(); memcpy(out + 1, &mv, 2);
      tcp_frame_(out, 11); break;
    }
    case 42: { // GET_ADVERT_PATH, last signed advertisement observed
      if (len < 34) { err(6); break; }
      auto it = std::find_if(tcp_advert_paths_.begin(), tcp_advert_paths_.end(),
          [&](const TcpAdvertPath &p) { return memcmp(p.key, data + 2, 32) == 0; });
      if (it == tcp_advert_paths_.end()) { err(2); break; }
      out[0] = 22; put32(1, it->received); out[5] = it->path_len;
      size_t n = mesh::Packet::writePath(out + 6, it->path, it->path_len);
      tcp_frame_(out, 6 + n); break;
    }
    case 43:
      out[0] = 23; put32(5, 19000); tcp_frame_(out, 9); break;
    case 57: { // SEND_ANON_REQ: public nearby repeater queries only
      if (len < 34 || len > 35 || data[33] < 1 || data[33] > 3 ||
          (len == 35 && (!mesh::Packet::isValidPathLen(data[34]) || (data[34] & 63U))) ||
          mesh_->self_id.matches(data + 1)) { err(6); break; }
      const uint32_t now = millis();
      tcp_guests_.erase(std::remove_if(tcp_guests_.begin(), tcp_guests_.end(),
          [now](const PendingGuest &p) { return now - p.started >= 60000U; }), tcp_guests_.end());
      if (tcp_guests_.size() >= 16) { err(3); break; }
      const uint32_t delay = tcp_guest_last_send_ && static_cast<int32_t>(tcp_guest_last_send_ - now) > 0 ? tcp_guest_last_send_ - now : 0;
      if (delay > 15000U) { err(4); break; }
      mesh::Identity peer(data + 1); uint8_t secret[32]; mesh_->self_id.calcSharedSecret(secret, peer);
      uint8_t payload[6]{};
      uint32_t tag = rtc_clock_.getCurrentTimeUnique();
      memcpy(payload, &tag, 4); payload[4] = data[33]; payload[5] = len == 35 ? data[34] : 0;
      auto *pkt = mesh_->createAnonDatagram(PAYLOAD_TYPE_ANON_REQ, mesh_->self_id, peer, secret, payload, sizeof(payload));
      memset(secret, 0, sizeof(secret));
      if (!pkt) { err(3); break; }
      PendingGuest p{}; memcpy(p.key, data + 1, 32); p.tag = tag; p.started = now;
      tcp_guests_.push_back(p); tcp_guest_last_send_ = now + delay + 800U;
      const uint32_t airtime = radio_wrapper_->getEstAirtimeFor(pkt->getRawLength());
      mesh_->sendZeroHop(pkt, delay);
      ESP_LOGI(TAG, "Guest query type=%u peer=%02x%02x%02x tag=%u delay=%u", (unsigned)data[33], data[1],data[2],data[3],(unsigned)tag,(unsigned)delay);
      tcp_sent_(tag, delay + 3000 + airtime * 6, false);
      break;
    }
    case 58: {
      if (len < 2 || len > 3 || (data[1] & 0xe0)) { err(6); break; }
      const auto prev = contact_prefs_;
      contact_prefs_.flags = data[1];
      if (len == 3) contact_prefs_.max_hops = std::min<uint8_t>(64, data[2]);
      if (!tcp_save_contact_prefs_()) { contact_prefs_=prev; err(5); } else ok();
      break;
    }
    case 59:
      out[0] = 25; out[1] = contact_cache_only_ ? 0 : contact_prefs_.flags; out[2] = contact_prefs_.max_hops; tcp_frame_(out, 3); break;
    case 60: // no app-controlled companion repeat frequencies
      out[0] = 26; tcp_frame_(out, 1); break;
    case 61: // app may confirm YAML path width, not override it
      if (len == 3 && data[1] == 0 && data[2] == path_hash_size_ - 1) ok(); else err(6);
      break;
    case 52: { // SEND_PATH_DISCOVERY_REQ: flood a base-only telemetry request
      if (len != 34 || data[1] != 0) { err(6); break; }
      int idx = tcp_find_contact_(data + 2, 32);
      if (idx < 0) { err(2); break; }
      const uint32_t now = millis();
      if ((tcp_last_send_ && now - tcp_last_send_ < 1000U) ||
          (tcp_remote_.command && now - tcp_remote_.started < 120000U)) { err(4); break; }
      const auto &ct = tcp_contacts_[idx];
      mesh::Identity peer(ct.key); uint8_t secret[32]; mesh_->self_id.calcSharedSecret(secret, peer);
      uint8_t payload[13]{};
      uint32_t tag = rtc_clock_.getCurrentTimeUnique();
      memcpy(payload, &tag, 4);
      payload[4] = 0x03; payload[5] = 0xfd; // REQ_TYPE_GET_TELEMETRY_DATA, inverse TELEM_PERM_BASE (0x02)
      rng_.random(payload + 9, 4);
      auto *pkt = mesh_->createDatagram(PAYLOAD_TYPE_REQ, peer, secret, payload, sizeof(payload));
      memset(secret, 0, sizeof(secret));
      if (!pkt) { err(3); break; }
      tcp_remote_.command = 52; tcp_remote_.tag = tag; tcp_remote_.started = now;
      memcpy(tcp_remote_.key, ct.key, 32); tcp_last_send_ = now;
      uint32_t airtime = radio_wrapper_->getEstAirtimeFor(pkt->getRawLength());
      if (const auto *scope = tcp_effective_scope_()) {
        uint16_t codes[2]{scope->calcTransportCode(pkt), 0};
        mesh_->sendFlood(pkt, codes, 0U, path_hash_size_);
      } else mesh_->sendFlood(pkt, uint32_t{0}, path_hash_size_);
      tcp_sent_(tag, 1000 + airtime * 16, true);
      break;
    }
    case 54: {
      if (len == 2 && (data[1] == 0 || data[1] == 1)) {
        memset(tcp_scope_.key, 0, sizeof(tcp_scope_.key)); tcp_unscoped_ = data[1] == 1; ok(); break;
      }
      if (len != 18 || data[1] != 0) { err(6); break; }
      TransportKey requested{}; memcpy(requested.key, data + 2, 16);
      if (requested.isNull()) { tcp_scope_ = requested; tcp_unscoped_ = false; ok(); break; }
      bool matched = false;
      for (const auto &key : region_keys_) if (memcmp(key.key, requested.key, 16) == 0) { tcp_scope_ = key; matched = true; break; }
      if (matched) { tcp_unscoped_ = false; ok(); }
      else { memset(tcp_scope_.key, 0, sizeof(tcp_scope_.key)); tcp_unscoped_ = false; err(6); }
      break;
    }
    case 63: {
      if (len == 1) { tcp_default_scope_name_.clear(); tcp_default_scope_ = TransportKey{}; ok(); break; }
      if (len != 48) { err(6); break; }
      const size_t n = strnlen(reinterpret_cast<const char *>(data + 1), 31);
      if (!n || n == 31) { err(6); break; }
      std::string name(reinterpret_cast<const char *>(data + 1), n);
      if (name[0] != '#') name.insert(name.begin(), '#');
      bool matched = false;
      for (size_t i = 0; i < region_keys_.size(); ++i) {
        if (name == region_names_[i] && memcmp(data + 32, region_keys_[i].key, 16) == 0) {
          tcp_default_scope_ = region_keys_[i]; tcp_default_scope_name_.assign(reinterpret_cast<const char *>(data + 1), n); matched = true; break;
        }
      }
      if (matched) ok(); else err(6);
      break;
    }
    case 64:
      out[0] = 28;
      if (tcp_default_scope_name_.empty()) tcp_frame_(out, 1);
      else { memcpy(out + 1, tcp_default_scope_name_.data(), tcp_default_scope_name_.size()); memcpy(out + 32, tcp_default_scope_.key, 16); tcp_frame_(out, 48); }
      break;
    case 55: { // CMD_SEND_CONTROL_DATA: allow only standard local node discovery.
      if ((len != 7 && len != 11) || (data[1] != 0x80 && data[1] != 0x81) || !data[2]) { err(6); break; }
      if (start_discovery_(data + 1, len - 1, true)) ok(); else err(4);
      break;
    }
    case 56: {
      if (len != 2) { err(6); break; }
      out[0] = 24; out[1] = data[1];
      if (data[1] == 0) {
        uint16_t mv = board_.getBattMilliVolts();
        memcpy(out + 2, &mv, 2); put32(4, millis() / 1000);
        uint16_t errors = mesh_->_err_flags; memcpy(out + 8, &errors, 2);
        out[10] = static_cast<uint8_t>(packet_mgr_->getOutboundTotal()); tcp_frame_(out, 11);
      } else if (data[1] == 1) {
        int16_t noise = radio_wrapper_->getNoiseFloor(); memcpy(out + 2, &noise, 2);
        out[4] = static_cast<uint8_t>(static_cast<int8_t>(radio_wrapper_->getLastRSSI()));
        out[5] = static_cast<uint8_t>(static_cast<int8_t>(radio_wrapper_->getLastSNR() * 4));
        put32(6, mesh_->getTotalAirTime() / 1000); put32(10, mesh_->getReceiveAirTime() / 1000); tcp_frame_(out, 14);
      } else if (data[1] == 2) {
        put32(2, radio_wrapper_->getPacketsRecv()); put32(6, radio_wrapper_->getPacketsSent());
        put32(10, mesh_->getNumSentFlood()); put32(14, mesh_->getNumSentDirect());
        put32(18, mesh_->getNumRecvFlood()); put32(22, mesh_->getNumRecvDirect());
        put32(26, radio_wrapper_->getPacketsRecvErrors()); tcp_frame_(out, 30);
      } else err(6);
      break;
    }
    case 28:
      // No keep-alive connection table is implemented; requests use individual encrypted datagrams.
      err(2); break;
    case 29:
      if (len != 33) { err(6); break; }
      if (memcmp(data + 1, tcp_remote_.key, 32) == 0) tcp_remote_.command = 0;
      ok(); break;
    case 23: case 24:
      out[0] = 15; tcp_frame_(out, 1); break; // no identity export or import
    default: err(1); break;
  }
}

void MeshCoreComponent::on_message_received(const std::string &channel, const std::string &payload, float rssi, float snr) {
  if (!valid_chat_text(payload)) {
    ESP_LOGW(TAG, "Dropping invalid UTF-8 or binary chat payload (%u bytes)", (unsigned) payload.size());
    return;
  }
  ++rx_channel_messages_;
  ESP_LOGD(TAG, "rx [%s]: %u bytes rssi=%.1f snr=%.1f", channel.c_str(), (unsigned) payload.size(), rssi, snr);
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
  // A signed advert proves its identity, not its clock. Never adopt RF time.
  (void) mesh_timestamp;
}

void MeshCoreComponent::sync_trusted_clock_(uint32_t ts, bool from_source) {
  if (ts < MESH_TIME_FLOOR) return;
  const uint32_t old = rtc_clock_.getCurrentTime();
  const bool first = !trusted_clock_;
  const bool backwards = old > ts && old - ts > 60U;
  if (first || backwards) rtc_clock_.resetTrusted(ts);
  else if (ts > old + 2U || old > ts + 2U) rtc_clock_.setCurrentTime(ts);
  trusted_clock_ = mesh_time_synced_ = true;
  clock_from_source_ = from_source;
  bool changed = false;
  // Repair LOCAL contact update times poisoned by earlier firmware. Keep
  // the peer's advertised timestamp separate, and do not reset RF ACL replay state.
  for (auto &ct : tcp_contacts_) {
    if (ct.lastmod > ts + 60U) { ct.lastmod = ts; changed = true; }
  }
  if (changed) tcp_contacts_changed_();
  if (first || backwards) ESP_LOGI(TAG, "Mesh RTC synchronized by %s: %u -> %u", from_source ? "ESPHome time" : "allowed app", (unsigned)old, (unsigned)ts);
  if (!last_time_save_ || backwards || ts > last_time_save_ + 3600U) {
    if (mesh_time_pref_.save(&ts) && global_preferences->sync()) last_time_save_ = ts;
  }
}

void MeshCoreComponent::poll_clock_() {
#ifdef USE_TIME
  if (!time_source_) return;
  const uint32_t now = millis();
  if (last_clock_poll_ms_ && now - last_clock_poll_ms_ < 30000U) return;
  last_clock_poll_ms_ = now;
  const auto t = time_source_->now();
  if (t.is_valid()) sync_trusted_clock_(static_cast<uint32_t>(t.timestamp), true);
#endif
}

bool MeshCoreComponent::test_advert(bool flood, const std::string &scope_name) {
  if (!ready_ || !mesh_ || (!flood && !scope_name.empty())) return false;
  const uint32_t now = millis();
  if (now - last_zero_hop_advert_ms_ < 5000U || now - last_flood_advert_ms_ < 5000U) {
    ESP_LOGW(TAG, "Advert test refused: wait at least 5 seconds between adverts");
    return false;
  }
  if (scope_name.empty()) return send_self_advert_(flood);
  const std::string canonical = scope_name[0] == '#' ? scope_name : "#" + scope_name;
  for (size_t i = 0; i < region_names_.size(); ++i) {
    if (region_names_[i] == canonical) return send_self_advert_(true, &region_keys_[i]);
  }
  ESP_LOGW(TAG, "Advert test refused: scope not configured");
  return false;
}

bool MeshCoreComponent::send_self_advert_(bool flood, const TransportKey *scope) {
  CrashScope trace(CrashStage::Advert, flood ? 1U : 0U);
  crash_note_operation(CrashStage::Advert, flood ? 1U : 0U);
  if (!this->ready_ || !this->mesh_ || rf_active_ || rf_requested_) return false;
  uint8_t adv_type = this->repeater_ ? ADV_TYPE_REPEATER : ADV_TYPE_CHAT;

  AdvertDataBuilder builder = this->gps_valid_
      ? AdvertDataBuilder(adv_type, this->node_name().c_str(), this->gps_lat_, this->gps_lng_)
      : AdvertDataBuilder(adv_type, this->node_name().c_str());

  uint8_t buf[MAX_ADVERT_DATA_SIZE];
  uint8_t len = builder.encodeTo(buf);

  mesh::Packet *pkt = this->mesh_->createAdvert(this->mesh_->self_id, buf, len);
  if (pkt == nullptr) {
    // Never convert a failed explicitly scoped advert into an unscoped retry.
    if (!scope) {
      if (flood) { flood_retry_pending_ = true; flood_retry_ms_ = millis(); }
      else { zero_hop_retry_pending_ = true; zero_hop_retry_ms_ = millis(); }
    }
    ESP_LOGW(TAG, "self-advert: createAdvert failed (pool free=%d), retry=%s",
             this->packet_mgr_->getFreeCount(), scope ? "manual" : "5s");
    return false;
  }
  if (flood) {
    if (scope) {
      uint16_t codes[2]{scope->calcTransportCode(pkt), 0};
      mesh_->sendFlood(pkt, codes, 0U, path_hash_size_);
    } else mesh_->sendFlood(pkt, uint32_t{0}, path_hash_size_);
    last_flood_advert_ms_ = millis(); flood_retry_pending_ = false; ++tx_flood_adverts_queued_;
  } else {
    mesh_->sendZeroHop(pkt);
    last_zero_hop_advert_ms_ = millis(); zero_hop_retry_pending_ = false; ++tx_zero_hop_adverts_queued_;
  }
  // Dispatcher owns the queued packet.
  ESP_LOGI(TAG, "self-advert queued: '%s' %s type=%d (%u bytes), epoch=%u",
           node_name().c_str(), flood ? (scope ? "scoped flood" : "unscoped flood") : "zero-hop",
           adv_type, (unsigned) len, (unsigned) rtc_clock_.getCurrentTime());
  return true;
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
      fnv1_hash(std::string("meshcore.identity.") + storage_id()));

  uint8_t blob[PRV_KEY_SIZE + PUB_KEY_SIZE];
  if (this->identity_pref_.load(&blob)) {
    this->mesh_->self_id.readFrom(blob, sizeof(blob));
    ESP_LOGCONFIG(TAG, "Loaded persistent identity from preferences");
    return true;
  }

  // An explicit rename namespace must already contain the old identity.
  // Fail closed on a typo or unreadable preferences instead of silently creating a new node.
  if (!storage_id_.empty() && storage_id_ != node_name_) {
    ESP_LOGE(TAG, "No existing identity for storage_id %s; refusing to generate a replacement. Restore the exact previous node_name or supply the existing static private_key.", storage_id().c_str());
    return false;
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
  CrashScope trace(CrashStage::RxAdvert, 0);
  // Never enter upstream's parser until every optional field is bounded.
  if (!contact_safety::valid_advert(app_data, app_data_len, MAX_ADVERT_DATA_SIZE)) return;
  AdvertDataParser parser(app_data, static_cast<uint8_t>(app_data_len));
  const char *name = (parser.isValid() && parser.hasName()) ? parser.getName() : "<unknown>";
  ESP_LOGD(TAG, "advert from %02x%02x%02x%02x: '%s' type=%d%s",
           id.pub_key[0], id.pub_key[1], id.pub_key[2], id.pub_key[3],
           name, parser.getType(),
           parser.hasLatLon() ? " (has GPS)" : "");
  this->owner_->bump_rtc_from_mesh(timestamp);
  if (parser.isValid() && !id.matches(self_id)) {
    ++owner_->rx_adverts_;
    owner_->tcp_note_advert_path_(id, packet);
  }
  if (parser.isValid() && parser.hasName() && !id.matches(self_id))
    owner_->tcp_note_contact_(id, parser.getType(), name, timestamp,
       parser.hasLatLon() ? parser.getIntLat() : 0, parser.hasLatLon() ? parser.getIntLon() : 0, packet->getPathHashCount());
  if (parser.isValid() && parser.getType() == ADV_TYPE_REPEATER && packet->getPathHashCount() == 0 && !(packet->hasTransportCodes() && packet->transport_codes[0] == 0 && packet->transport_codes[1] == 0)) this->owner_->note_neighbor(id, name, _radio->getLastRSSI(), _radio->getLastSNR());
}

void EsphomeMesh::onControlDataRecv(mesh::Packet *packet) {
  CrashScope trace(CrashStage::RxControl, 0);
  // Native companion applications maintain their own discovery tags.
  // Mirror the original 0x8e push independently of the HA scan filter.
  if (owner_->tcp_started_ && packet->payload_len <= 172) {
    uint8_t out[176]{0x8e};
    out[1] = static_cast<uint8_t>(packet->_snr);
    const float rssi = _radio->getLastRSSI();
    out[2] = static_cast<uint8_t>(static_cast<int8_t>(std::max(-128.0f, std::min(127.0f, rssi))));
    out[3] = packet->path_len;
    memcpy(out + 4, packet->payload, packet->payload_len);
    owner_->tcp_frame_(out, 4 + packet->payload_len);
  }
  owner_->receive_control_(packet);
}

bool MeshCoreComponent::discover_repeaters() {
  uint8_t req[10]{0x80, static_cast<uint8_t>(1U << ADV_TYPE_REPEATER)};
  if (!ready_ || !mesh_) return false;
  rng_.random(req + 2, 4);
  return start_discovery_(req, sizeof(req), false);
}

bool MeshCoreComponent::start_discovery_(const uint8_t *payload, size_t len, bool from_app) {
  CrashScope trace(CrashStage::DiscoveryStart, from_app ? 1U : 0U);
  crash_note_operation(CrashStage::DiscoveryStart, from_app ? 1U : 0U);
  if (!ready_ || !mesh_ || rf_active_ || rf_requested_ || (len != 6 && len != 10) ||
      (payload[0] != 0x80 && payload[0] != 0x81) || !payload[1]) return false;
  uint32_t now = millis();
  if (discovery_started_ && now - discovery_started_ms_ < (from_app ? 5000U : 60000U)) {
    ESP_LOGW(TAG, "Discovery busy: scan rate limited");
    return false;
  }
  auto *pkt = mesh_->createControlData(payload, len);
  if (!pkt) return false;
  memcpy(&discovery_tag_, payload + 2, 4);
  discovery_filter_ = payload[1];
  discovery_started_ms_ = now;
  discovery_started_ = discovery_active_ = true;
  discovery_from_app_ = from_app;
  discovery_results_.clear();
  mesh_->sendZeroHop(pkt);
  ESP_LOGI(TAG, "Zero-hop discovery queued (filter 0x%02x, 60 s window)", discovery_filter_);
  publish_discovery_();
  return true;
}

void MeshCoreComponent::publish_discovery_() {
  if (sensors_) sensors_->publish_discovery_results(discovery_results_.size());
  if (!last_message_sensor_) return;
  std::string summary = discovery_active_ ? "Scanning: " : discovery_started_ ? "Finished: " : "Not scanned: ";
  summary += std::to_string(discovery_results_.size()) + " replies";
  for (const auto &r : discovery_results_) {
    char key[17]{};
    for (size_t i = 0; i < 8; ++i) snprintf(key + i * 2, 3, "%02x", r.key[i]);
    char item[100];
    snprintf(item, sizeof(item), "; %s %d dBm SNR local %.1f/remote %.1f dB", key, r.rssi, r.local_snr / 4.0f, r.remote_snr / 4.0f);
    if (summary.size() + strlen(item) > 250) break;
    summary += item;
  }
  last_message_sensor_->publish_discovery_summary(summary);
}

void MeshCoreComponent::receive_control_(mesh::Packet *packet) {
  CrashScope trace(CrashStage::DiscoveryRx, 0);
  // MeshCore v1.17.1 control discovery is zero-hop and unauthenticated.
  if (!packet || !packet->isRouteDirect() || packet->getPathHashCount() != 0 ||
      packet->hasTransportCodes() || packet->payload_len < 6) return;
  const uint8_t *data = packet->payload;
  const uint8_t kind = data[0] & 0xf0;
  const size_t len = packet->payload_len;
  const uint32_t now = millis();
  if (kind == 0x80) {
    if ((len != 6 && len != 10) || (data[0] != 0x80 && data[0] != 0x81) ||
        !forwarding_enabled() || !(data[1] & (1U << ADV_TYPE_REPEATER))) return;
    uint32_t since = 0;
    if (len == 10) memcpy(&since, data + 6, 4);
    // The configuration is loaded on boot. Use the first available mesh RTC
    // timestamp for this boot rather than rejecting every incremental scan.
    if (!discovery_mod_ts_) discovery_mod_ts_ = rtc_clock_.getCurrentTime();
    if (since > discovery_mod_ts_ || (discovery_replied_ && now - discovery_reply_ms_ < 30000U)) return;
    uint8_t reply[6 + PUB_KEY_SIZE]{};
    reply[0] = 0x90 | ADV_TYPE_REPEATER;
    reply[1] = static_cast<uint8_t>(packet->_snr);
    memcpy(reply + 2, data + 2, 4);
    memcpy(reply + 6, mesh_->self_id.pub_key, PUB_KEY_SIZE);
    auto *resp = mesh_->createControlData(reply, (data[0] & 1) ? 14 : sizeof(reply));
    if (!resp) return;
    uint32_t random_delay = 0;
    rng_.random(reinterpret_cast<uint8_t *>(&random_delay), 4);
    mesh_->sendZeroHop(resp, 500U + random_delay % 4500U);
    discovery_replied_ = true; discovery_reply_ms_ = now;
    ESP_LOGD(TAG, "Discovery response queued (zero-hop)");
    return;
  }
  if (kind != 0x90 || (len != 14 && len != 6 + PUB_KEY_SIZE) ||
      !discovery_active_ || now - discovery_started_ms_ >= 60000U) return;
  const uint8_t type = data[0] & 0x0f;
  if (type > 7 || !(discovery_filter_ & (1U << type))) return;
  uint32_t tag; memcpy(&tag, data + 2, 4);
  if (tag != discovery_tag_ || memcmp(data + 6, mesh_->self_id.pub_key, len - 6) == 0) return;
  const uint8_t key_len = len - 6;
  const int16_t rssi = static_cast<int16_t>(radio_wrapper_->getLastRSSI());
  const int8_t local_snr = packet->_snr, remote_snr = static_cast<int8_t>(data[1]);
  bool duplicate = false;
  for (auto &r : discovery_results_) {
    if (r.key_len == key_len && memcmp(r.key, data + 6, key_len) == 0) {
      duplicate = true; break;
    }
  }
  if (duplicate || discovery_results_.size() >= 32) return;
  DiscoveryResult result{};
  memcpy(result.key, data + 6, key_len);
  result.key_len = key_len; result.type = type; result.rssi = rssi;
  result.local_snr = local_snr; result.remote_snr = remote_snr;
  discovery_results_.push_back(result);
  ESP_LOGI(TAG, "Discovery reply %02x%02x%02x%02x type=%u RSSI=%d dBm SNR local=%.1f remote=%.1f dB (unverified)",
      result.key[0], result.key[1], result.key[2], result.key[3], type, rssi, local_snr / 4.0f, remote_snr / 4.0f);
  // Only full repeater identities enter the neighbor observation table.
  // Discovery does not authorize RF admin or create trusted contacts.
  if (type == ADV_TYPE_REPEATER && key_len == PUB_KEY_SIZE) {
    mesh::Identity id(data + 6);
    const int idx = tcp_find_contact_(data + 6, PUB_KEY_SIZE);
    const char *name = idx >= 0 ? tcp_contacts_[idx].name : "";
    note_neighbor(id, name, rssi, local_snr / 4.0f, true);
  }
  publish_discovery_();
}

void EsphomeMesh::onAnonDataRecv(mesh::Packet *packet, const uint8_t *secret,
                                 const mesh::Identity &sender, uint8_t *data, size_t len) {
  CrashScope trace(CrashStage::RxAnon, 0);
  if (len >= 6 && packet->isRouteDirect() && packet->getPathHashCount() == 0 &&
      !packet->hasTransportCodes() && data[4] >= 1 && data[4] <= 3 &&
      mesh::Packet::isValidPathLen(data[5]) && (data[5] & 63U) == 0) {
    if (!owner_->is_repeater()) return;
    const uint32_t now = millis();
    if (owner_->guest_reply_ms_ && now - owner_->guest_reply_ms_ < 2000U) return;
    uint8_t reply[150]{};
    memcpy(reply, data, 4);
    const uint32_t ts = getRTCClock()->getCurrentTime();
    memcpy(reply + 4, &ts, 4);
    size_t pos = 8;
    if (data[4] == 1) {
      if (owner_->forwarding_enabled()) {
        if (owner_->flood_max_ && owner_->flood_max_unscoped_) { reply[pos++] = '*'; }
        for (const auto &name : owner_->region_names_) {
          if (!owner_->flood_max_) break;
          const size_t start = !name.empty() && name[0] == '#' ? 1 : 0;
          const size_t n = name.size() - start;
          if (!n || pos + n + 2 >= sizeof(reply)) continue;
          if (pos > 8) reply[pos++] = ',';
          memcpy(reply + pos, name.data() + start, n); pos += n;
        }
      }
    } else if (data[4] == 2) {
      // Only public node name, no private owner fields or credentials.
      const auto &name = owner_->node_name();
      const size_t n = std::min<size_t>(name.size(), sizeof(reply) - pos - 1);
      memcpy(reply + pos, name.data(), n); pos += n; reply[pos++] = '\n';
    } else {
      reply[pos++] = owner_->forwarding_enabled() ? 0 : 0x80;
    }
    auto *resp = createDatagram(PAYLOAD_TYPE_RESPONSE, sender, secret, reply, pos);
    if (resp) { sendZeroHop(resp, 600); owner_->guest_reply_ms_ = now; }
    return;
  }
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
    else sendFlood(reply, 300, owner_->path_hash_size_);
  }
}

int EsphomeMesh::searchPeersByHash(const uint8_t *hash) {
  if (remote_active_ && millis() - remote_last_ms_ >= 1800000U) {
    remote_active_ = false;
    memset(remote_secret_, 0, sizeof(remote_secret_));
  }
  peer_match_count_ = 0;
  if (owner_->remote_enabled() && remote_active_ && remote_peer_.isHashMatch(hash))
    peer_matches_[peer_match_count_++] = -1;
  for (size_t i = 0; i < owner_->tcp_guests_.size() && peer_match_count_ < 4; ++i) {
    const auto &guest = owner_->tcp_guests_[i];
    if (millis() - guest.started >= 60000U || memcmp(guest.key, hash, PATH_HASH_SIZE) != 0 ||
        owner_->tcp_find_contact_(guest.key, 32) >= 0 ||
        (remote_active_ && remote_peer_.matches(guest.key))) continue;
    bool already_matched = false;
    for (int j = 0; j < peer_match_count_; ++j) {
      if (peer_matches_[j] <= -2 &&
          memcmp(owner_->tcp_guests_[static_cast<size_t>(-2 - peer_matches_[j])].key, guest.key, 32) == 0) {
        already_matched = true; break;
      }
    }
    if (!already_matched) peer_matches_[peer_match_count_++] = -2 - static_cast<int>(i);
  }
  for (size_t i = 0; i < owner_->tcp_contacts_.size() && peer_match_count_ < 4; ++i) {
    const auto &ct = owner_->tcp_contacts_[i];
    if (memcmp(ct.key, hash, PATH_HASH_SIZE) != 0) continue;
    if (remote_active_ && remote_peer_.matches(ct.key)) continue;
    peer_matches_[peer_match_count_++] = static_cast<int>(i);
  }
  return peer_match_count_;
}

void EsphomeMesh::getPeerSharedSecret(uint8_t *dest, int idx) {
  memset(dest, 0, PUB_KEY_SIZE);
  if (idx < 0 || idx >= peer_match_count_) return;
  int match = peer_matches_[idx];
  if (match <= -2) {
    size_t i = static_cast<size_t>(-2 - match);
    if (i < owner_->tcp_guests_.size()) self_id.calcSharedSecret(dest, owner_->tcp_guests_[i].key);
  } else if (match == -1) { if (remote_active_) memcpy(dest, remote_secret_, PUB_KEY_SIZE); }
  else if (static_cast<size_t>(match) < owner_->tcp_contacts_.size())
    self_id.calcSharedSecret(dest, owner_->tcp_contacts_[match].key);
}

bool EsphomeMesh::onPeerPathRecv(mesh::Packet *packet, int idx, const uint8_t *secret, uint8_t *path, uint8_t path_len, uint8_t extra_type, uint8_t *extra, uint8_t extra_len) {
  if (idx < 0 || idx >= peer_match_count_ || !mesh::Packet::isValidPathLen(path_len)) return false;
  int match = peer_matches_[idx];
  if (match <= -2) return false; // guest queries are zero-hop direct only
  if (match < 0) {
    if (!remote_active_) return false;
    remote_path_len_ = mesh::Packet::copyPath(remote_path_, path, path_len);
    match = owner_->tcp_find_contact_(remote_peer_.pub_key, 32);
  }
  if (match >= 0) return owner_->tcp_peer_path_(packet, match, secret, path, path_len, extra_type, extra, extra_len);
  return false;
}

void EsphomeMesh::onAckRecv(mesh::Packet *packet, uint32_t ack_crc) {
  owner_->tcp_ack_(packet, ack_crc);
}

void EsphomeMesh::onPeerDataRecv(mesh::Packet *packet, uint8_t type, int idx, const uint8_t *secret, uint8_t *data, size_t len) {
  CrashScope trace(CrashStage::RxPeer, type);
  if (idx < 0 || idx >= peer_match_count_) return;
  int match = peer_matches_[idx];
  if (match <= -2) {
    const size_t i = static_cast<size_t>(-2 - match);
    if (i < owner_->tcp_guests_.size()) owner_->tcp_guest_response_(owner_->tcp_guests_[i].key, type, data, len);
    return;
  }
  if (match == -1 && owner_->tcp_guest_response_(remote_peer_.pub_key, type, data, len)) return;
  if (match >= 0 || type != PAYLOAD_TYPE_REQ) {
    if (match < 0) match = owner_->tcp_find_contact_(remote_peer_.pub_key, 32);
    if (match >= 0) owner_->tcp_peer_data_(packet, match, secret, type, data, len);
    return;
  }
  // Contact recognition alone never grants repeater permissions.
  if (!remote_active_ || len < 5 || packet->hasTransportCodes()) return;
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
    stats.rx_errors = owner_->radio_wrapper_->getPacketsRecvErrors();
    memcpy(reply + 4, &stats, sizeof(stats));
    reply_len = 4 + sizeof(stats);
  } else if (data[4] == 3) {
    reply_len = 4 + owner_->make_telemetry_(reply + 4, sizeof(reply) - 4);
  } else if (data[4] == 6 && len >= 11 && data[5] == 0 && data[10] >= 1 && data[10] <= 32 && data[9] <= 3) {
    uint16_t offset; memcpy(&offset, data + 7, 2);
    const uint8_t count = data[6], order = data[9], prefix = data[10];
    const uint32_t now = millis();
    std::vector<const MeshCoreComponent::Neighbor *> active;
    for (const auto &n : owner_->neighbors_) if (now - n.seen < owner_->neighbor_timeout_ms_) active.push_back(&n);
    std::sort(active.begin(), active.end(), [now, order](const auto *a, const auto *b) {
      if (order == 0) return now - a->seen < now - b->seen;
      if (order == 1) return now - a->seen > now - b->seen;
      if (order == 2) return a->snr > b->snr;
      return a->snr < b->snr;
    });
    uint16_t total = active.size(), returned = 0; size_t pos = 8;
    for (size_t i = offset; i < active.size() && returned < count && pos + prefix + 5 <= sizeof(reply); ++i) {
      const auto *n = active[i]; memcpy(reply + pos, n->key, prefix); pos += prefix;
      uint32_t age = (now - n->seen) / 1000; memcpy(reply + pos, &age, 4); pos += 4;
      reply[pos++] = static_cast<uint8_t>(n->snr); ++returned;
    }
    memcpy(reply + 4, &total, 2); memcpy(reply + 6, &returned, 2); reply_len = pos;
  } else if (data[4] == 7) {
    int n = snprintf(reinterpret_cast<char *>(reply + 4), sizeof(reply) - 4, "ESPHome MeshCore\n%.64s\n", owner_->node_name().c_str());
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

void MeshCoreComponent::set_channel_scope(const std::string &channel, const std::string &scope) {
  const std::string canonical = scope[0] == '#' ? scope : "#" + scope;
  TransportKey key{};
  SHA256 sha;
  sha.update(canonical.data(), canonical.size());
  sha.finalize(key.key, sizeof(key.key));
  channel_scopes_.push_back({channel, key});
}

void MeshCoreComponent::add_region(const std::string &name) {
  const std::string canonical = name[0] == '#' ? name : "#" + name;
  TransportKey key{};
  SHA256 sha;
  sha.update(canonical.data(), canonical.size());
  sha.finalize(key.key, sizeof(key.key));
  region_keys_.push_back(key);
  region_names_.push_back(canonical);
}

void MeshCoreComponent::note_neighbor(const mesh::Identity &id, const char *name, float rssi, float snr, bool from_discovery) {
  const uint32_t now = millis();
  for (auto &n : neighbors_) {
    if (memcmp(n.key, id.pub_key, sizeof(n.key)) == 0) {
      n.seen = now; n.rssi = static_cast<int16_t>(rssi); n.snr = static_cast<int8_t>(snr * 4);
      n.discovery_only = from_discovery;
      if (!from_discovery && strlen(name) <= 31 && valid_chat_text(name)) { memset(n.name, 0, sizeof(n.name)); memcpy(n.name, name, strlen(name)); }
      return;
    }
  }
  Neighbor n{};
  memcpy(n.key, id.pub_key, sizeof(n.key));
  n.seen = now;
  n.discovery_only = from_discovery;
  if (strlen(name) <= 31 && valid_chat_text(name)) memcpy(n.name, name, strlen(name));
  n.rssi = static_cast<int16_t>(rssi); n.snr = static_cast<int8_t>(snr * 4);
  if (neighbors_.size() < 32) neighbors_.push_back(n);
  else {
    size_t oldest = 0;
    for (size_t i = 1; i < neighbors_.size(); ++i) if (now - neighbors_[i].seen > now - neighbors_[oldest].seen) oldest = i;
    neighbors_[oldest] = n;
  }
}

void MeshCoreComponent::publish_radio_registers_() {
#if defined(USE_SX1262)
  if (!radio_wrapper_->isInRecvMode()) return;
  uint8_t sync[2]{}, gain{0}, iq{0}, frf[4]{};
  const int16_t a = radio_->readRegister(RADIOLIB_SX126X_REG_LORA_SYNC_WORD_MSB, sync, 2);
  const int16_t b = radio_->readRegister(RADIOLIB_SX126X_REG_RX_GAIN, &gain, 1);
  const int16_t d = radio_->readRegister(RADIOLIB_SX126X_REG_IQ_CONFIG, &iq, 1);
  const int16_t e = radio_->readRegister(RADIOLIB_SX126X_REG_RF_FREQUENCY_0, frf, 4);
  char buf[210];
  if (a || b || d || e) {
    snprintf(buf, sizeof(buf), "Register read error: sync=%d gain=%d IQ=%d FRF=%d", a,b,d,e);
  } else {
    snprintf(buf, sizeof(buf), "Sync=%02X%02X RXgain=%02X IQreg=%02X FRFraw=%02X%02X%02X%02X | Config %.3f MHz BW%.1f SF%d CR4/%d",
      sync[0],sync[1],gain,iq,frf[0],frf[1],frf[2],frf[3], (double)LORA_FREQ,(double)LORA_BW,(int)LORA_SF,(int)LORA_CR);
  }
  if (last_message_sensor_) last_message_sensor_->publish_radio_registers(buf);
  ESP_LOGD(TAG, "%s", buf);
#endif
}

bool MeshCoreComponent::request_radio_reference(bool enabled) {
#if defined(USE_SX1262)
  if (!ready_ || !radio_ || !radio_wrapper_ || rf_active_ || rf_requested_) return false;
  reference_requested_ = enabled;
  if (enabled) reference_started_ms_ = millis();
  ESP_LOGI(TAG, "SX1262 reference RX requested: %s (10 min maximum requested duration)", enabled ? "on" : "off");
  return true;
#else
  (void) enabled;
  return false;
#endif
}

void MeshCoreComponent::update_radio_reference_() {
#if defined(USE_SX1262)
  if (reference_requested_ && millis() - reference_started_ms_ >= 600000U)
    reference_requested_ = false;
  if (reference_requested_ == reference_active_ || !radio_wrapper_->isInRecvMode()) return;
  // Do not disturb TX, a detected reception or a pending RX-done interrupt.
  if (radio_wrapper_->isReceivingPacket()) return;
  const uint32_t irq = radio_->getIrqFlags();
  if (irq & (RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_HEADER_VALID |
             RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED)) return;
  if (digitalRead(P_LORA_DIO_1) == HIGH) return;
  // One receive re-arm at a quiet boundary. The dispatcher owns the next startRecv.
  // A new RF packet arriving in this short transition could be lost.
  radio_wrapper_->idle();
  radio_->observe_rx = false;
  radio_->reference_mode = reference_requested_;
  if (reference_requested_) {
    const auto timing = radio_wrapper_->calcMaxPacketMillis(
        LORA_SF, LORA_BW, LORA_CR, radio_wrapper_->preambleLengthForSF(LORA_SF));
    radio_->setPreambleMillis(timing.preambleMillis);
    radio_->setMaxPayloadMillis(timing.payloadMillis);
  } else {
    radio_->setPreambleMillis(66);
    radio_->setMaxPayloadMillis(3934);
  }
  reference_active_ = reference_requested_;
  monitor_peak_ = NAN;
  monitor_rssi_ = NAN;
  ESP_LOGI(TAG, "SX1262 reference RX %s; frequency, power and RF-switch unchanged",
           reference_active_ ? "active" : "inactive");
#endif
}

// Tests are intentionally RX-only, with a fixed time limit and no persisted settings.
bool MeshCoreComponent::request_rf_test(int sf, int offset_khz, bool boost, bool sweep) {
#if defined(USE_SX1262)
  if (!ready_ || !radio_ || !radio_wrapper_ || rf_active_ || rf_requested_ ||
      reference_active_ || reference_requested_ || discovery_active_ ||
      (sf != 7 && sf != 8) || offset_khz < -20 || offset_khz > 20 ||
      LORA_FREQ + offset_khz / 1000.0f < 863.0f ||
      LORA_FREQ + offset_khz / 1000.0f > 870.0f ||
      (sweep && (LORA_FREQ - 0.020f < 863.0f || LORA_FREQ + 0.020f > 870.0f))) {
    ESP_LOGW(TAG, "RF test refused: busy, invalid profile or reference/discovery active");
    return false;
  }
  rf_sf_ = sf; rf_offset_ = sweep ? 0 : offset_khz;
  rf_boost_ = boost; rf_sweep_ = sweep; rf_step_ = 0;
  rf_switch_ab_ = false;
  rf_requested_ms_ = millis(); rf_requested_ = true;
  rf_results_.clear(); rf_summary_ = "Waiting for idle radio and empty outbound queue";
  ESP_LOGI(TAG, "RF test requested: SF%d offset %+d kHz boost=%d sweep=%d", sf, rf_offset_, boost, sweep);
  return true;
#else
  (void) sf; (void) offset_khz; (void) boost; (void) sweep;
  return false;
#endif
}

bool MeshCoreComponent::request_rf_switch_ab_test() {
#if defined(USE_SX1262) && defined(ESPHOME_MESHCORE_RXEN) && defined(ESPHOME_MESHCORE_TXEN)
  // Use the configured on-air profile, unchanged gain, two equal RX-only windows.
  if (!request_rf_test(LORA_SF, 0, true, false)) return false;
  rf_switch_ab_ = true;
  ESP_LOGI(TAG, "RF switch A/B requested: configured mapping then alternate mapping, 120 s each");
  return true;
#else
  ESP_LOGW(TAG, "RF switch A/B requires SX1262 and both external RF switch pins");
  return false;
#endif
}

void MeshCoreComponent::stop_rf_test() {
  rf_requested_ = false;
  if (rf_active_) { rf_restore_ = true; rf_restore_ms_ = 0; }
  else rf_summary_ = "Stopped before start";
}

#if defined(USE_SX1262)
bool MeshCoreComponent::apply_rf_test_profile_(int sf, int offset_khz, bool boost, bool alternate_switch) {
  // Dispatcher is suspended, and the wrapper TX interlock is already active.
  radio_wrapper_->idle();
  radio_->observe_rx = false;
  const int16_t st = radio_->standby();
  const int16_t fr = st == RADIOLIB_ERR_NONE ? radio_->setFrequency(LORA_FREQ + offset_khz / 1000.0f) : st;
  const int16_t sp = fr == RADIOLIB_ERR_NONE ? radio_->setSpreadingFactor(sf) : fr;
  const int16_t ga = sp == RADIOLIB_ERR_NONE ? radio_->setRxBoostedGainMode(boost) : sp;
  if (st || fr || sp || ga) {
    ESP_LOGE(TAG, "RF profile failed: standby=%d frequency=%d SF=%d gain=%d", st, fr, sp, ga);
    return false;
  }
#if defined(ESPHOME_MESHCORE_RXEN) && defined(ESPHOME_MESHCORE_TXEN)
  // Only change the external mapping in the dedicated RX-only test.
  // The original mapping is also installed on every restore attempt before TX unlock.
  const bool swapped = static_cast<bool>(ESPHOME_MESHCORE_RF_SWAP) != alternate_switch;
  if (rf_switch_ab_) {
    if (!radio_wrapper_->rx_test_lock) return false;
    // Standby first, both control pins low before changing the RadioLib pin table.
    digitalWrite(ESPHOME_MESHCORE_RXEN, LOW);
    digitalWrite(ESPHOME_MESHCORE_TXEN, LOW);
    radio_->setRfSwitchPins(swapped ? ESPHOME_MESHCORE_TXEN : ESPHOME_MESHCORE_RXEN,
                           swapped ? ESPHOME_MESHCORE_RXEN : ESPHOME_MESHCORE_TXEN);
  }
#else
  (void) alternate_switch;
#endif
  radio_wrapper_->startRecv();
  if (!radio_wrapper_->isInRecvMode()) {
    ESP_LOGE(TAG, "RF profile RX start failed");
    return false;
  }
#if defined(ESPHOME_MESHCORE_RXEN) && defined(ESPHOME_MESHCORE_TXEN)
  if (rf_switch_ab_) {
    rf_rxen_level_ = digitalRead(ESPHOME_MESHCORE_RXEN);
    rf_txen_level_ = digitalRead(ESPHOME_MESHCORE_TXEN);
    if (rf_rxen_level_ != (swapped ? LOW : HIGH) ||
        rf_txen_level_ != (swapped ? HIGH : LOW)) {
      ESP_LOGE(TAG, "RF switch RX GPIO mismatch: RXEN=%d TXEN=%d expected swapped=%d",
               rf_rxen_level_, rf_txen_level_, swapped);
      return false;
    }
    ESP_LOGI(TAG, "RF switch RX mapping %s: RXEN=%d TXEN=%d swapped=%d",
             alternate_switch ? "alternate" : "configured", rf_rxen_level_, rf_txen_level_, swapped);
  }
#endif
  return true;
}

void MeshCoreComponent::start_rf_test_step_() {
  rf_rx_base_ = radio_wrapper_->getPacketsRecv();
  rf_errors_base_ = radio_wrapper_->getPacketsRecvErrors();
  for (size_t i = 0; i < 6; ++i) rf_irq_base_[i] = radio_->irq_counts[i];
  rf_best_rssi_ = NAN; rf_best_snr_ = NAN;
  rf_step_ms_ = millis();
  char buf[100];
  if (rf_switch_ab_) {
    snprintf(buf, sizeof(buf), "RF switch %s %d/2 RXEN=%d TXEN=%d SF%d boost=%s",
             rf_step_ == 0 ? "A configured" : "B alternate", rf_step_ + 1,
             rf_rxen_level_, rf_txen_level_, rf_sf_, rf_boost_ ? "on" : "off");
  } else {
    snprintf(buf, sizeof(buf), "RX-only SF%d %+.0f kHz boost=%s step %d/%d",
             rf_sf_, (double) rf_offset_, rf_boost_ ? "on" : "off", rf_step_ + 1, rf_sweep_ ? 9 : 1);
  }
  rf_summary_ = buf;
  ESP_LOGI(TAG, "%s; %.3f MHz", buf, (double) LORA_FREQ + rf_offset_ / 1000.0);
}

void MeshCoreComponent::finish_rf_test_step_() {
  char buf[220];
  snprintf(buf, sizeof(buf), "SF%d %+d kHz boost=%d RX=%u err=%u pre=%u hdr=%u badhdr=%u CRC=%u bestRSSI=%.1f SNR=%.1f",
           rf_sf_, rf_offset_, rf_boost_,
           (unsigned)(radio_wrapper_->getPacketsRecv() - rf_rx_base_),
           (unsigned)(radio_wrapper_->getPacketsRecvErrors() - rf_errors_base_),
           (unsigned)(radio_->irq_counts[0] - rf_irq_base_[0]),
           (unsigned)(radio_->irq_counts[2] - rf_irq_base_[2]),
           (unsigned)(radio_->irq_counts[3] - rf_irq_base_[3]),
           (unsigned)(radio_->irq_counts[4] - rf_irq_base_[4]),
           (double)rf_best_rssi_, (double)rf_best_snr_);
  if (rf_switch_ab_) {
    char result[280];
    snprintf(result, sizeof(result), "%s RXEN=%d TXEN=%d %s",
             rf_step_ == 0 ? "A configured" : "B alternate", rf_rxen_level_, rf_txen_level_, buf);
    ESP_LOGI(TAG, "RF switch A/B result: %s", result);
    // Full results in the log; retain last result in the HA summary.
    rf_results_ = result;
  } else {
    ESP_LOGI(TAG, "RF test result: %s", buf);
    rf_results_ = buf;
  }
}

void MeshCoreComponent::restore_rf_test_() {
  if (rf_restore_ms_ && millis() - rf_restore_ms_ < 2000U) return;
  rf_restore_ms_ = millis();
  if (!apply_rf_test_profile_(LORA_SF, 0, rf_original_boost_)) {
    rf_summary_ = "Restore failed; TX locked, retrying original RF profile";
    return;
  }
  radio_wrapper_->rx_test_lock = false;
  rf_active_ = rf_restore_ = false;
  monitor_peak_ = NAN; monitor_rssi_ = NAN;
  rf_summary_ = "Restored; " + rf_results_;
  ESP_LOGI(TAG, "RF test restored original frequency/SF/gain%s; mesh resumed",
           rf_switch_ab_ ? "/RF-switch" : "");
  rf_switch_ab_ = false;
}
#endif

bool MeshCoreComponent::service_rf_test_() {
#if defined(USE_SX1262)
  if (rf_requested_ && !rf_active_) {
    if (millis() - rf_requested_ms_ >= 15000U) {
      rf_requested_ = false; rf_summary_ = "Cancelled: radio or queue busy";
      ESP_LOGW(TAG, "%s", rf_summary_.c_str());
      return false;
    }
    if (!radio_wrapper_->isInRecvMode() || packet_mgr_->getOutboundTotal() != 0 ||
        radio_wrapper_->isReceivingPacket() || digitalRead(P_LORA_DIO_1) == HIGH) return false;
    const uint32_t irq = radio_->getIrqFlags();
    if (irq & (RADIOLIB_SX126X_IRQ_RX_DONE | RADIOLIB_SX126X_IRQ_HEADER_VALID |
               RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED)) return false;
    rf_original_boost_ = radio_->getRxBoostedGainMode();
    if (rf_switch_ab_) rf_boost_ = rf_original_boost_;
    rf_active_ = true; rf_requested_ = false;
    radio_wrapper_->rx_test_lock = true;
    if (!apply_rf_test_profile_(rf_sf_, rf_offset_, rf_boost_)) {
      rf_results_ = "Profile setup failed";
      rf_restore_ = true; rf_restore_ms_ = 0;
    } else start_rf_test_step_();
  }
  if (!rf_active_) return false;
  if (rf_restore_) { restore_rf_test_(); return true; }

  // Do not decode MeshCore payloads, update contacts, ACK or forward test packets.
  // The wrapper still consumes RX interrupts and maintains raw packet counters.
  uint8_t bytes[MAX_TRANS_UNIT + 1];
  radio_->getIrqFlags();
  const int len = radio_wrapper_->recvRaw(bytes, MAX_TRANS_UNIT);
  if (len > 0) {
    const float rssi = radio_wrapper_->getLastRSSI(), snr = radio_wrapper_->getLastSNR();
    if (std::isnan(rf_best_rssi_) || rssi > rf_best_rssi_) rf_best_rssi_ = rssi;
    if (std::isnan(rf_best_snr_) || snr > rf_best_snr_) rf_best_snr_ = snr;
    if (rf_switch_ab_) {
      ESP_LOGI(TAG, "RF switch %s packet: len=%d RSSI=%.1f SNR=%.1f",
               rf_step_ == 0 ? "A configured" : "B alternate", len, (double)rssi, (double)snr);
    } else {
      ESP_LOGI(TAG, "RF test packet: SF%d %+d kHz len=%d RSSI=%.1f SNR=%.1f", rf_sf_, rf_offset_, len, (double)rssi, (double)snr);
    }
  }
  // Let upstream expire stale activity IRQs; no channel scan or TX.
  radio_wrapper_->isReceivingPacket();
  const uint32_t duration = rf_sweep_ ? 45000U : 120000U;
  if (millis() - rf_step_ms_ >= duration) {
    finish_rf_test_step_();
    static const int offsets[] = {0,-5,5,-10,10,-15,15,-20,20};
    if (rf_switch_ab_ && rf_step_ == 0) {
      ++rf_step_;
      if (apply_rf_test_profile_(rf_sf_, rf_offset_, rf_boost_, true)) start_rf_test_step_();
      else { rf_results_ = "Alternate RF switch setup failed"; rf_restore_ = true; rf_restore_ms_ = 0; }
    } else if (rf_sweep_ && rf_step_ < 8) {
      ++rf_step_; rf_offset_ = offsets[rf_step_];
      if (apply_rf_test_profile_(rf_sf_, rf_offset_, rf_boost_)) start_rf_test_step_();
      else { rf_results_ = "Sweep profile failed"; rf_restore_ = true; rf_restore_ms_ = 0; }
    } else { rf_restore_ = true; rf_restore_ms_ = 0; }
  }
  return true;
#else
  return false;
#endif
}

void MeshCoreComponent::poll_radio_monitor_() {
#if defined(USE_SX1262)
  if (reference_active_) return; // no extra diagnostic SPI reads during reference test
  const uint32_t now = millis();
  // SPI access remains on the dispatcher loop, never in the ISR.
  if (radio_wrapper_->isInRecvMode()) {
    if (now - monitor_irq_ms_ >= 20U) {
      monitor_irq_ms_ = now;
      radio_->getIrqFlags();
    }
    if (now - monitor_rssi_ms_ >= 100U) {
      monitor_rssi_ms_ = now;
      const float sample = radio_->getRSSI(false);
      if (std::isfinite(sample) && sample < 0 && sample >= -160) {
        monitor_rssi_ = sample;
        if (std::isnan(monitor_peak_) || sample > monitor_peak_) monitor_peak_ = sample;
      }
    }
  }
  if (now - monitor_publish_ms_ >= 10000U) {
    monitor_publish_ms_ = now;
    if (sensors_) {
      sensors_->publish_radio_irq_preamble(radio_->irq_counts[0]);
      sensors_->publish_radio_irq_sync(radio_->irq_counts[1]);
      sensors_->publish_radio_irq_header_valid(radio_->irq_counts[2]);
      sensors_->publish_radio_irq_header_error(radio_->irq_counts[3]);
      sensors_->publish_radio_irq_crc_error(radio_->irq_counts[4]);
      sensors_->publish_radio_irq_rx_done(radio_->irq_counts[5]);
      sensors_->publish_radio_current_rssi(monitor_rssi_);
      sensors_->publish_radio_peak_rssi(monitor_peak_);
    }
    monitor_peak_ = NAN;
    monitor_rssi_ = NAN;
    publish_radio_registers_();
  }
#endif
}

void MeshCoreComponent::publish_stats_() {
  CrashScope trace(CrashStage::Stats, 0);
  if (last_message_sensor_) last_message_sensor_->publish_crash_summary(crash_summary);
  const uint32_t now = millis();
  const uint32_t elapsed = now - last_stats_ms_;
  const uint32_t tx = mesh_->getTotalAirTime();
  const uint32_t delta = tx - last_tx_airtime_;
  last_tx_airtime_ = tx;
  last_stats_ms_ = now;
  mesh_->log_forward_summary_();
  neighbors_.erase(std::remove_if(neighbors_.begin(), neighbors_.end(), [this, now](const Neighbor &n) {
    return now - n.seen >= neighbor_timeout_ms_;
  }), neighbors_.end());
  if (last_message_sensor_) {
    std::string summary;
    for (const auto &n : neighbors_) {
      const uint32_t age_min = (now - n.seen) / 60000U;
      char item[100];
      snprintf(item, sizeof(item), "%s%s [%02x%02x] %d dBm, %uh %02um ago%s", summary.empty() ? "" : "; ", n.name[0] ? n.name : "Unknown", n.key[0], n.key[1], n.rssi, (unsigned) (age_min / 60U), (unsigned) (age_min % 60U), n.discovery_only ? " (unverified scan)" : "");
      if (summary.size() + strlen(item) > 250) break;
      summary += item;
    }
    last_message_sensor_->publish_neighbor_summary(summary.empty() ? "No direct repeater heard" : summary);
  }
  if (!sensors_) return;
  const size_t active = neighbors_.size();
  sensors_->publish_rx_adverts(rx_adverts_);
  sensors_->publish_rx_channel_messages(rx_channel_messages_);
  sensors_->publish_rx_direct_messages(rx_direct_messages_);
  sensors_->publish_tx_zero_hop_adverts_queued(tx_zero_hop_adverts_queued_);
  sensors_->publish_tx_flood_adverts_queued(tx_flood_adverts_queued_);
  sensors_->publish_radio_rx_packets(radio_wrapper_->getPacketsRecv());
  sensors_->publish_radio_rx_errors(radio_wrapper_->getPacketsRecvErrors());
  const auto &diag = radio_->diagnostics;
  sensors_->publish_radio_crc_errors(diag.crc);
  sensors_->publish_radio_header_errors(diag.header);
  sensors_->publish_radio_spi_errors(diag.spi);
  sensors_->publish_radio_other_errors(diag.other);
  sensors_->publish_radio_rx_start_errors(diag.start);
  sensors_->publish_radio_last_error(diag.last_error);
  sensors_->publish_radio_last_error_uptime(diag.has_error ? diag.last_error_ms / 1000.0f : NAN);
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
  int denial = allowed ? -1 : 0;
  if (allowed && packet->isRouteFlood()) {
    allowed = !mesh::isFloodHopLimitExceeded(packet, flood_max_, flood_max_unscoped_, flood_max_advert_);
    if (!allowed) denial = 1;
    if (allowed) {
      const uint8_t size = packet->getPathHashSize();
      const uint8_t count = packet->getPathHashCount();
      uint8_t matches = 0;
      if (size < 1 || size > 3) { allowed = false; denial = 2; }
      else {
        for (uint8_t i = 0; i < count; ++i) if (mesh_->self_id.isHashMatch(packet->path + i * size, size)) ++matches;
        if (matches >= (size == 1 ? 2 : 1)) { allowed = false; denial = 3; }
      }
    }
    if (allowed && packet->hasTransportCodes()) {
      allowed = false;
      for (size_t i = 0; i < region_keys_.size(); ++i) {
        if (region_keys_[i].calcTransportCode(packet) == packet->transport_codes[0]) {
          allowed = true;
          if (i < region_names_.size()) forward_policy_scope_ = region_names_[i].c_str();
          break;
        }
      }
      if (!allowed) denial = 4;
    }
  }
  if (allowed) {
    ++forward_allowed_;
    forward_policy_reason_ = "allowed";
  } else {
    ++forward_denied_;
    static const char *const reasons[] = {"disabled", "hop-limit", "invalid-path", "loop", "unknown-region"};
    if (denial >= 0 && denial < 5) {
      ++forward_denial_counts_[denial];
      forward_policy_reason_ = reasons[denial];
    } else forward_policy_reason_ = "denied";
  }
  return allowed;
}

bool EsphomeMesh::allowPacketForward(const mesh::Packet *packet) {
  return this->owner_->allow_forward(packet);
}

namespace {
// A short diagnostic correlation ID, not a unique identity or an authentication token.
// TRACE includes its path length in MeshCore's hash, so RX/TX IDs can differ for TRACE.
void forward_log_id(const mesh::Packet *packet, char (&out)[9]) {
  uint8_t hash[MAX_HASH_SIZE];
  packet->calculatePacketHash(hash);
  static const char hex[] = "0123456789abcdef";
  for (size_t i = 0; i < 4; ++i) {
    const uint8_t byte = i < sizeof(hash) ? hash[i] : 0;
    out[2*i] = hex[byte >> 4];
    out[2*i+1] = hex[byte & 15];
  }
  out[8] = '\0';
}
}

bool EsphomeMesh::forward_log_slot_() {
  const uint32_t now = millis();
  if (now - fwd_log_window_ms_ >= 10000U) {
    fwd_log_window_ms_ = now;
    fwd_log_lines_ = 0;
  }
  if (fwd_log_lines_ >= 20) { ++fwd_log_suppressed_; return false; }
  ++fwd_log_lines_;
  return true;
}

void EsphomeMesh::logRxRaw(float snr, float rssi, const uint8_t raw[], int len) {
#ifdef USE_MESHCORE_OBSERVER
  owner_->observer_.capture(snr, rssi, raw, len);
#endif
  if (!owner_->tcp_started_ || owner_->tcp_client_ < 0 || !raw || len <= 0) return;
  if (len > 173 || owner_->tcp_tx_size_ > 4096) {
    if (!owner_->tcp_raw_drop_reported_) {
      owner_->tcp_raw_drop_reported_ = true;
      ESP_LOGW(TAG, "TCP live RX frame skipped: raw=%d backlog=%u", len, (unsigned)owner_->tcp_tx_size_);
    }
    return;
  }
  uint8_t out[176];
  out[0] = 0x88; // upstream PUSH_CODE_LOG_RX_DATA
  out[1] = static_cast<uint8_t>(static_cast<int8_t>(std::max(-128.0f, std::min(127.0f, snr * 4.0f))));
  out[2] = static_cast<uint8_t>(static_cast<int8_t>(std::max(-128.0f, std::min(127.0f, rssi))));
  memcpy(out + 3, raw, len);
  if (owner_->tcp_frame_(out, len + 3) && !owner_->tcp_raw_reported_) {
    owner_->tcp_raw_reported_ = true;
    ESP_LOGI(TAG, "TCP live RX 0x88 queued: raw=%d bytes", len);
  }
}

mesh::DispatcherAction EsphomeMesh::onRecvPacket(mesh::Packet *packet) {
  const uint32_t rx_meta = (static_cast<uint32_t>(packet->getPayloadType()) << 16) |
      (static_cast<uint32_t>(packet->getPathHashSize()) << 8) | packet->getPathHashCount();
  CrashScope trace(CrashStage::RxPacket, rx_meta);
  if (crash_record_ready) { crash_crumb.rx = rx_meta; crash_crumb.rx_ms = millis(); }
  if (!owner_->is_repeater()) return mesh::Mesh::onRecvPacket(packet);
  ++fwd_rx_;
  const auto type = packet->getPayloadType();
  const auto hops = packet->getPathHashCount();
  const auto hash_size = packet->getPathHashSize();
  const bool flood = packet->isRouteFlood();
  const bool scoped = packet->hasTransportCodes();
  const int rssi = (int)_radio->getLastRSSI();
  const float snr = packet->getSNR();
  char id[9];
  forward_log_id(packet, id);
  const uint32_t dup_before = owner_->tables_.getNumDirectDups() + owner_->tables_.getNumFloodDups();
  owner_->forward_policy_reason_ = "not-evaluated";
  owner_->forward_policy_scope_ = scoped ? "scoped" : "unscoped";

  // Call the original implementation exactly once. Its dedup counters are
  // observed, never queried via wasSeen() again, which would mutate them.
  const auto action = mesh::Mesh::onRecvPacket(packet);
  const bool duplicate = dup_before != owner_->tables_.getNumDirectDups() + owner_->tables_.getNumFloodDups();
  const bool scheduled = action != ACTION_RELEASE && action != ACTION_MANUAL_HOLD;
  if (duplicate) ++fwd_dup_;
  if (scheduled) ++fwd_scheduled_;
  else if (action == ACTION_RELEASE) ++fwd_release_;

  if (forward_log_slot_()) {
    ESP_LOGI(TAG, "[FWD] RX id=%s type=%u route=%s hops=%u hash=%u scope=%s RSSI=%d SNR=%.1f policy=%s dup=%u action=%s delay=%lu ms",
             id, (unsigned)type, flood ? "flood" : "direct", (unsigned)hops,
             (unsigned)hash_size, owner_->forward_policy_scope_, rssi, (double)snr,
             owner_->forward_policy_reason_, (unsigned)duplicate,
             scheduled ? "retransmit" : (action == ACTION_RELEASE ? "release" : "hold"),
             scheduled ? (unsigned long)(action & 0xFFFFFFU) : 0UL);
  }
  return action;
}

void EsphomeMesh::log_forward_tx_(mesh::Packet *packet, int len, bool success) {
  CrashScope trace(CrashStage::TxLog, success ? 1U : 0U);
  if (!owner_->is_repeater()) return;
  const bool flood = packet->isRouteFlood();
  const uint8_t hops = packet->getPathHashCount();
  const uint8_t size = packet->getPathHashSize();
  // Own floods start with an empty path. A forwarded flood has our appended
  // hash as its final hop. Direct ACKs can be queued inside upstream code,
  // so do not infer their origin from the path alone.
  const bool forwarded = flood && hops > 0 && size >= 1 && size <= 3 &&
      (unsigned)hops * size <= MAX_PATH_SIZE &&
      self_id.isHashMatch(packet->path + (hops - 1) * size, size);
  if (forwarded) {
    if (success) ++fwd_flood_tx_; else ++fwd_flood_fail_;
  } else {
    if (success) ++fwd_other_tx_; else ++fwd_other_fail_;
  }
  if (!forward_log_slot_()) return;
  char id[9];
  forward_log_id(packet, id);
  ESP_LOGI(TAG, "[FWD] TX_%s id=%s class=%s type=%u hops=%u hash=%u len=%d",
           success ? "DONE" : "FAIL", id,
           forwarded ? "forwarded-flood" : (flood ? "other-flood" : "direct-unclassified"),
           (unsigned)packet->getPayloadType(), (unsigned)hops, (unsigned)size, len);
}

void EsphomeMesh::logTx(mesh::Packet *packet, int len) {
  log_forward_tx_(packet, len, true);
#ifdef USE_MESHCORE_OBSERVER
  // Only our own freshly transmitted signed advert; no forwarded adverts or chat.
  if (owner_->observer_.publishes_own_adverts() && packet &&
      packet->getPayloadType() == PAYLOAD_TYPE_ADVERT && packet->getPathHashCount() == 0 &&
      packet->payload_len >= PUB_KEY_SIZE + 4 + 64 &&
      memcmp(packet->payload, self_id.pub_key, PUB_KEY_SIZE) == 0 &&
      packet->getRawLength() > 0 && packet->getRawLength() <= 255) {
    uint8_t raw[255];
    const uint8_t size = packet->writeTo(raw);
    owner_->observer_.capture(NAN, NAN, raw, size, true);
  }
#endif
}

void EsphomeMesh::logTxFail(mesh::Packet *packet, int len) {
  log_forward_tx_(packet, len, false);
}

void EsphomeMesh::log_forward_summary_() {
  if (!owner_->is_repeater()) return;
  const auto *d = owner_->forward_denial_counts_;
  ESP_LOGI(TAG, "[FWD] Summary since boot: enabled=%u rx=%lu dup=%lu retransmit=%lu release=%lu allowed=%lu denied=%lu",
           (unsigned)owner_->forwarding_enabled(), (unsigned long)fwd_rx_,
           (unsigned long)fwd_dup_, (unsigned long)fwd_scheduled_, (unsigned long)fwd_release_,
           (unsigned long)owner_->forward_allowed_, (unsigned long)owner_->forward_denied_);
  ESP_LOGI(TAG, "[FWD] Denied: disabled=%lu hop-limit=%lu invalid-path=%lu loop=%lu unknown-region=%lu",
           (unsigned long)d[0], (unsigned long)d[1], (unsigned long)d[2],
           (unsigned long)d[3], (unsigned long)d[4]);
  ESP_LOGI(TAG, "[FWD] TX: forwarded-flood done=%lu fail=%lu other done=%lu fail=%lu queue=%d free=%d budget=%lu ms suppressed=%lu",
           (unsigned long)fwd_flood_tx_, (unsigned long)fwd_flood_fail_,
           (unsigned long)fwd_other_tx_, (unsigned long)fwd_other_fail_,
           _mgr->getOutboundTotal(), _mgr->getFreeCount(), getRemainingTxBudget(),
           (unsigned long)fwd_log_suppressed_);
}

void EsphomeMesh::onGroupDataRecv(mesh::Packet *packet, uint8_t type,
                                  const mesh::GroupChannel &channel, uint8_t *data, size_t len) {
  CrashScope trace(CrashStage::RxGroup, type);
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
    if (memcmp(ch.channel.hash, channel.hash, PATH_HASH_SIZE) == 0 &&
        memcmp(ch.channel.secret, channel.secret, sizeof(ch.channel.secret)) == 0) {
      channel_name = ch.name;
      break;
    }
  }

  if (channel_name == "Unknown") return;
  this->owner_->queue_tcp_chat(channel_name, payload, sender_ts, static_cast<int8_t>(packet->getSNR() * 4), packet->isRouteFlood() ? packet->path_len : 0xff);
  this->owner_->on_message_received(channel_name, payload, rssi, snr);
}

}  // namespace meshcore
}  // namespace esphome
