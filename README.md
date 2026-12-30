# ESPHome MeshCore

An ESPHome external component for running a [MeshCore](https://github.com/meshcore-dev/MeshCore) LoRa node alongside Home Assistant sensors and automations. This fork adds regional repeater routing, RF-switch support, diagnostics and an optional TCP Companion interface.

> **Experimental development firmware.** ESPHome 2026.11.1 / Arduino / PlatformIO, classic ESP32 + Waveshare Core1262-868M: an earlier build was installed successfully and the iOS app connected over TCP and listed configured channels. The latest contact, message persistence, dynamic-channel, telemetry and scope changes still require compilation and RF/client verification. Do not deploy as unattended public infrastructure until tested. This project is not an official MeshCore or ESPHome release.

## Features

| Feature | Implementation status |
|---|---|
| SX1262 / SX1276 / SX1278 radio | Existing upstream component and fork; verify board-specific wiring |
| ESPHome channel TX/RX, persistent identity, HA sensors/actions | Existing functionality |
| Repeater | Flood limits, moderate loop detection, regional allowlist, periodic adverts, HA forwarding control |
| TCP Companion | Optional one-client IPv4 allowlist, channel chat, app onboarding, device info |
| Regional chat | Public/hashtag PSKs, per-channel fixed outgoing scopes, allowed TCP scope selection |
| App-owned channels | 16 total slots; reserved Public slot, persistent writable non-YAML slots |
| Contacts and direct messages | Bounded 256-contact store, signed-advert discovery, direct/flood chat and ACK handling; experimental |
| Repeater management | Password-authenticated read-only inbound status/telemetry/neighbor requests; outbound login/status and repeater CLI frames; experimental |
| Weather telemetry | Optional existing ESPHome sensor IDs, CayenneLPP local and authenticated remote requests |
| Inbox | 128 shared unread messages, optional compact NVS snapshot (up to 128, space permitting) |
| HA diagnostics | Packet/airtime counters, noise floor, direct repeater count and summary |

No BLE Companion interface, full upstream Companion command set, room-server implementation, persistent full chat history, or global topology map. Incoming remote administration is read-only: no remote reboot/configuration/CLI execution. TCP protocol level 8 is advertised for supported commands; not full upstream v13 compatibility.

## MQTT observer (experimental, opt-in)

```yaml
# Add to an existing meshcore block; time_id must reference a trusted ESPHome time source.
meshcore:
  time_id: my_clock
  mqtt_observer:
    iata: AMS
    broker: mqtt.meshcore-analyzer.eu
```

This publishes received raw mesh packets (including ciphertext and RF metadata) and observer status to `meshcore/<IATA>/<PUBLIC_KEY>/packets` and `/status`. Public and hashtag payloads may be decryptable by third parties. Enable only if you intend to contribute this traffic to that external broker. No decrypted content, channel keys, or private identity key is exported. Only one WSS broker on port 443, path `/mqtt`, is supported. Server certificates and hostnames are verified against the ESP-IDF root bundle. The existing mesh identity signs the MeshCore v1 JWT-style token; fresh credentials are created on reconnect and a session is renewed before the one-hour token expires. No MQTT subscription, mesh injection or new RF transmissions. Optional `mqtt_observer.publish_own_adverts: true` also reports successfully transmitted **own signed advertisements** as direction `tx`; forwarded adverts and transmitted chat are excluded, RX remains unchanged. Optional `tcp_companion.allow_temporary_name: true` lets the already allowlisted TCP companion set a validated 1–31 byte display alias with the usual set-name command. This is RAM-only, expires after 30 minutes (or on reboot), and leaves YAML `node_name`, storage namespace and keys unchanged. Set the original name and send another advert after a verification; automatic expiry reannounces the original name once via zero-hop. Default for both options is false.

The online status now includes the reference MQTT bridge's hardware stats: uptime, internal heap/free minimum/largest block, reset reason, dispatcher RX/TX totals, radio receive errors, noise floor, TX/RX airtime, error flags, observer queue depth and broker slot health. Battery voltage is included only on a configured battery input with a nonzero reading. Offline status omits counters. The radio task copies a small snapshot every 30 seconds; the MQTT worker publishes it every minute without accessing radio state. A repeater with own-advert publishing enabled also sends one local advert after the initial MQTT connection per boot (never on every reconnect). Existing periodic intervals and RF settings remain user-configurable. Environmental sensors remain in ESPHome and the existing MeshCore telemetry; they are not added to public channel traffic.

A bounded eight-packet queue and separate low-priority worker isolate network work from radio dispatch; packets may be dropped when offline or overloaded. On low internal heap the observer defers connection instead of deliberately restarting the node. ESPHome API and TCP Companion remain configured as before. Monitor logs under `meshcore.observer`, including seen/published/dropped counters. The feature is compiled out if `mqtt_observer` is absent. See `examples/mqtt-observer.yaml` for compile-only configuration. Hardware memory/OTA size, TLS handshake, reconnect and on-air coexistence are not yet certified; pin the last known working revision for unattended deployment.

## Installation

Requires ESP32 with the Arduino framework and PlatformIO toolchain. The code uses the pinned MeshCore `companion-v1.19.0` and RadioLib 7.8.1 (commit `2325a38a89dd0f0e402c19f67fe910111da1e246`). This is a core-library upgrade, not the upstream standalone repeater/companion firmware. Custom TCP commands, storage, and access policy remain component-owned. Compile and verify on hardware before OTA. Do not also configure ESPHome SPI or a native LoRa component for the same radio. Use a suitable antenna and power supply.

```yaml
esp32:
  board: heltec_wifi_lora_32_V3
  toolchain: platformio
  framework:
    type: arduino

external_components:
  - source:
      type: git
      url: https://github.com/Thunderbird37/esphome-meshcore.git
      ref: main
    components: [meshcore]
    refresh: 1h
```

Pin a tested commit SHA instead of a moving branch for deployed devices. Use `refresh: 0s` while developing. If an editor reports an outdated schema, restart Device Builder or pin the intended SHA before building.

See [example.yaml](example.yaml) for a complete local-checkout configuration and [examples/tcp-companion.yaml](examples/tcp-companion.yaml) for a complete TCP/repeater/telemetry example. Set your own Wi-Fi credentials and IP in `secrets.yaml`; never commit secrets.

### Radio wiring

Example Heltec WiFi LoRa 32 V3 (SX1262); verify your board revision:

```yaml
meshcore:
  id: mesh_hub
  radio: sx1262
  sclk_pin: GPIO9
  miso_pin: GPIO11
  mosi_pin: GPIO10
  cs_pin: GPIO8
  reset_pin: GPIO12
  dio1_pin: GPIO14
  busy_pin: GPIO13
  tcxo_voltage: 1.6
  dio2_as_rf_switch: true
  frequency: 869.618
  bandwidth: 62.5
  spreading_factor: 8
  coding_rate: 8
  tx_power: 2
  node_name: ExampleNode
  channels:
    - name: Public
```

For external RF switch modules (e.g. Waveshare Core1262-868M), supply both `rxen_pin` and `txen_pin`, disable `dio2_as_rf_switch`, and set `rf_switch_inverted` only if the hardware requires swapped assignments. Both pins are low at idle. On the tested Waveshare Core1262-868M, the normal mapping (`rf_switch_inverted: false`, RXEN HIGH/TXEN LOW in RX) improved received RSSI by 35.7 dB compared with the swapped mapping and enabled reception of public MeshCore channel messages. This is hardware-specific evidence; TX and other revisions require separate validation. Verify the module polarity and TCXO voltage against its revision; never transmit without an antenna. SX127x uses DIO0 instead of BUSY and optional DIO1; see [examples/sx1276.yaml](examples/sx1276.yaml). Match the local network's frequency/BW/SF/CR rather than assuming the example is correct in every region.

## Configuration

| Setting | Default / description |
|---|---|
| `radio` | Required: sx1262, sx1276, sx1278 |
| `sclk_pin`, `miso_pin`, `mosi_pin`, `cs_pin`, `reset_pin` | Required, board-specific |
| `busy_pin`, `dio1_pin` | Required for SX1262 |
| `dio0_pin` | Required for SX127x; DIO1 optional |
| `frequency`, `bandwidth` | 869.618 MHz, 62.5 kHz |
| `spreading_factor`, `coding_rate` | 8, 5 (CR 4/5); match local mesh |
| `tx_power` | 17 dBm default; verify permitted ERP/EIRP, hardware and antenna |
| `tcxo_voltage`, `dio2_as_rf_switch`, `rx_boosted_gain` | 1.6 V, false, false (SX1262) |
| `rxen_pin`, `txen_pin`, `rf_switch_inverted` | Optional paired external RF switch pins; false |
| `node_name` | esphome-mesh; use a unique name, max 31 UTF-8 bytes for TCP |
| `storage_id` | Optional stable preference namespace; defaults to `node_name` for backward compatibility. For an existing node, set this to its exact previous name (case-sensitive) before renaming. |
| `private_key` | Optional secret hex identity; otherwise generated and persisted in NVS |
| `role` | companion (no transit) or repeater |
| `zero_hop_advert_interval` | 4h; periodic local announcement in repeater mode; 0s disables periodic local adverts |
| `flood_advert_interval` | 48h; periodic multi-hop announcement; 0s disables periodic floods |
| `neighbor_timeout` | 72h; direct neighbor observation lifetime in RAM |
| `advert_interval` | Legacy alias for the flood interval; do not combine with `flood_advert_interval` |
| `flood_max`, `flood_max_unscoped`, `flood_max_advert` | 16, 5, 5; 0–63 hops; zero disables that class |
| `regions` | []: no scoped flood transit; allowlist public region names |
| `channels` | Optional list of YAML-owned channels (name, optional key and scope). Omit for app-only management with TCP channel edits enabled. |
| `gps_latitude`, `gps_longitude` | Optional public advert coordinates; omit for no location |
| `remote_password` | Optional read-only repeater login secret; official clients commonly limit passwords to 15 characters, use random 12–15 printable ASCII characters without spaces |
| `tcp_companion` | Optional block; disabled unless configured |
| `telemetry` | Optional sensor IDs: temperature (°C), humidity (%), pressure (hPa) |
| `battery_pin` | Optional board voltage input; check hardware scaling |
| `path_hash_size` | 1–3 bytes per hop for locally originated floods; default 2 for repeaters, 1 for companions. Incoming forwarded paths retain their original width. |
| `firmware_version`, `path.hash.mode`, `owner.info` | Existing metadata options; legacy `path.hash.mode` is not a wire path width; use `path_hash_size` instead |

### Channels and scopes

Chat-channel PSKs and regional routing keys are separate. Public and hashtag keys are public knowledge, not confidential. A non-hashtag private channel requires an explicit 16- or 32-byte key (TCP supports 16-byte keys only). Generate a private 16-byte key with `openssl rand -hex 16` and share it securely.

```yaml
meshcore:
  # Add to your existing meshcore block:
  role: repeater
  zero_hop_advert_interval: 4h
  flood_advert_interval: 48h
  neighbor_timeout: 72h
  path_hash_size: 2
  flood_max: 16
  flood_max_unscoped: 5
  flood_max_advert: 5
  regions:
    - de-mitte
    - de-ni
    - de-ks-goe
  channels:
    - name: MyPrivateChannel
      key: !secret meshcore_private_channel_key
    - name: Public
      scope: de-mitte
    - name: "#dl-mitte"
      scope: de-mitte
    - name: "#ni"
      scope: de-ni
    - name: "#test"
      scope: de-ks-goe
```

This regional example follows the [MeshMitte scope guide](https://msh3.de/wordpress/scopes-regions/); use regions appropriate to your location. Public uses the standard MeshCore key; hashtag PSKs are the first 16 bytes of SHA-256 of the exact name including #. A channel scope must appear in `regions`. YAML-fixed scopes take precedence over application scope selection; app-owned channels use the currently selected allowed scope or unscoped. Unknown scoped floods are not forwarded. Region allowlists are routing policy, not a confidentiality boundary.

Forwarding limits and the airtime-budget factor (19, nominal 5% refill) reduce load but do not certify regulatory duty-cycle compliance. Monitor actual on-air usage, power and antenna gain. Avoid unnecessary wide-area test messages.

### TCP Companion

```yaml
meshcore:
  # Add to your existing meshcore block:
  tcp_companion:
    allowed_client: !secret meshcore_tcp_client_ip
    port: 5000
    allow_channel_edits: true
    persist_messages: false
    contact_cache_only: false  # Set true when the TCP client keeps discovered contacts.
```

Connect a supported MeshCore app using the ESP's LAN IPv4 address and TCP port 5000. The allowed client is the phone's source IPv4 as seen by the ESP, not the ESP address. Reserve that address and restrict the firewall to the intended client. During onboarding, confirm the exact YAML name, radio profile, power and GPS values (zero/disabled when unset); the Companion repeat flag is separate from the actual HA-controlled repeater. App provisioning cannot change the radio or identity.

**Security:** Native Companion TCP carries channel keys, chat and remote login passwords without transport encryption or cryptographic client authentication. The IPv4 allowlist is not a substitute for authentication. Never expose the port to the Internet, guest Wi-Fi or a shared/untrusted network; use a restrictive firewall and a trusted VPN for remote access. Enable only if needed. See [SECURITY.md](SECURITY.md).

- App slot 0 is reserved for Public; remaining YAML channels start at 1 in YAML order, regardless of Public's position in YAML. HA's implicit default is the first active channel (YAML first, otherwise app slot order). Use an explicit channel name for private HA automations.
- **Rename an existing node without changing its identity:** Set `storage_id` to the exact previous `node_name` (or its existing `storage_id` if already configured), and change only `node_name`. Example: `node_name: NewName` and `storage_id: OldName`. The old NVS namespace is reused for identity, channels, contact settings, contact snapshots, unread inbox, trusted RTC and remote-login replay state; no data is copied or erased. Keep `storage_id` unchanged on future renames. With an explicit different `storage_id` and no saved identity, the mesh refuses to start rather than generate a replacement; a configured static `private_key` still takes precedence. For a fresh node choose its initial name as storage ID. Rollback to older firmware must restore the original `node_name` as well. Sync unread messages before OTA; RAM-only records are not guaranteed to survive. Client databases keyed by public key retain the same identity, but cached display names may require a reconnect and a new advert.
- For fully app-managed channels, omit `channels:` (or set `channels: []`) and keep `tcp_companion.allow_channel_edits: true`. With no stored slot 0, the standard Public channel is offered automatically; an explicitly deleted Public slot remains empty across reboot. App-created channels are stored in NVS and survive restart/OTA. Region allowlists and radio settings remain YAML-owned.
- Migration from YAML-owned channels is manual: save existing names and private keys securely before removing the YAML list, then recreate the channels in the app, using the same keys for private channels. Previously stored dynamic slots may reappear. Unread messages for removed/reassigned channels may be discarded, so synchronize the inbox first. No automatic transfer of old YAML channel keys into NVS occurs.
- 16 total slots. YAML-owned slots cannot be overwritten or deleted by the app. App-owned slots can be created, edited and cleared if `allow_channel_edits` is true (default), and are stored in NVS. If a YAML slot later occupies a dynamic slot, YAML wins. Reordering YAML can change slot numbers; resync the app.
- Contacts learned from signed adverts or entered by the app: 256 in RAM, compact NVS persistence with automatic import of the previous 32-entry snapshot. Existing flash capacity may limit persistent entries; favourites and contacts with unread direct messages are prioritized and a warning reports the saved count. No partition changes or erase. Contact sync is streamed in bounded batches using a small index list, with a 768-byte queue watermark to leave room for live packet reports. App commands 38/58/59 configure persistent auto-add mode, type flags, max-hop limit and optional replacement of the oldest non-favourite when full. Default: all types, no hop restriction, overwrite enabled. Pending direct inbox contacts and active request peers are protected; if no eligible contact exists, new identities are only discovered. Advert-path cache: 256 in RAM.
- Channel and direct chat share a bounded 128-entry RAM inbox. On overflow the oldest channel message is discarded first; channel traffic cannot evict direct messages, and a new direct message evicts the oldest direct message only if no channel message is queued. With `persist_messages: true`, a compact variable-length NVS snapshot stores up to 128 unread messages after 30 seconds (and at orderly shutdown). Old 16-entry snapshots are imported once when no v3 snapshot exists. On smaller/full NVS partitions fewer messages may fit in flash; a warning reports the saved count, and remaining messages stay in RAM. No partition changes or NVS erase are performed. Failed writes retry after 60 seconds. It is an offline inbox, not a full conversation archive. Power loss before a save, a disconnected socket after queueing, or full storage can lose messages. No remote CLI responses are persisted. Private messages and keys may reside unencrypted in device flash.
- App scope selection only accepts configured region keys; the temporary override clears on disconnect, the default app scope lasts until restart. A fixed YAML channel scope cannot be overridden.
- Live packet logging uses upstream push 0x88 before packet deduplication, for RX logs, message path reconstruction and scope matching. As upstream, only packets fitting the 176-byte companion frame are sent (raw length <=173). Raw frames are not stored offline; under TCP backlog they are dropped in preference to chat. Scope labels still depend on the app's known region keys.
- The mesh RTC is independent of the ESPHome wall clock. It starts at the build epoch or last saved trusted time and synchronizes from the allowlisted companion app, including correcting future drift. RF timestamps are never used as time sources. Optional `time_id` references an existing ESPHome time component (e.g. SNTP or Home Assistant) for ongoing synchronization, preferred over app time. Old RF-derived RTC preferences are intentionally ignored. Peer advert timestamps remain peer-reported; local future-dated contact update times are repaired. No RF replay-highwater reset.
- Command 42 returns a RAM-cached signed advert path (256 identities, full-key lookup). Command 52 initiates scoped flood path discovery for a known contact with base-only telemetry, and returns upstream 0x8d when a matching path response arrives. The contact's stored outbound path is not automatically changed. Remote permission and RF reachability still apply.
- Command 57 supports public zero-hop region/owner/basic requests (0x01–0x03, zero return path). Up to 16 temporary pending requests, queued with 800 ms spacing, no persistent contact insertion or RF privilege. All valid zero-hop width encodings accepted. Device-info negotiation remains at the previously verified protocol v8 / 80-byte layout because the implementation is not a full v13 companion. Newer auto-add and discovery commands remain implemented; client UI availability can depend on the advertised version. Responses use 0x8c. The repeater answers corresponding local guest requests with public configured regions, public node name, or basic clock/forwarding status; rate limited, no login bypass.
- Outgoing login/status/CLI operations for discovered repeaters are experimental. Remote server logins to this device are separate, password-protected, one read-only session and expire after 30 minutes of inactivity. They support status, telemetry, neighbor list and owner info (unscoped only). Neither contact discovery nor TCP client permissions grant inbound RF admin rights.

### Home Assistant

```yaml
sensor:
  - platform: meshcore
    meshcore_id: mesh_hub
    rssi:
      name: Mesh RSSI
    snr:
      name: Mesh SNR
    rx_packets:
      name: Mesh RX Packets
    tx_packets:
      name: Mesh TX Packets
    rx_adverts:
      name: Mesh RX Adverts
    rx_channel_messages:
      name: Mesh RX Channel Messages
    rx_direct_messages:
      name: Mesh RX Direct Messages
    radio_rx_packets:
      name: Mesh Radio RX Packets
    radio_rx_errors:
      name: Mesh Radio RX Errors
    radio_crc_errors:
      name: Mesh Radio CRC Errors
    radio_header_errors:
      name: Mesh Radio Header Errors
    radio_spi_errors:
      name: Mesh Radio SPI Errors
    radio_other_errors:
      name: Mesh Radio Other RX Errors
    radio_rx_start_errors:
      name: Mesh Radio RX Start Errors
    radio_last_error:
      name: Mesh Radio Last Radio Error
    radio_last_error_uptime:
      name: Mesh Radio Last Radio Error Uptime
    tx_zero_hop_adverts_queued:
      name: Mesh Zero-Hop Adverts Queued
    tx_flood_adverts_queued:
      name: Mesh Flood Adverts Queued
    forward_allowed:
      name: Mesh Forward Allowed
    forward_denied:
      name: Mesh Forward Denied
    tx_airtime:
      name: Mesh TX Airtime
    rx_airtime:
      name: Mesh RX Airtime
    tx_duty_cycle:
      name: Mesh TX Duty Cycle
    noise_floor:
      name: Mesh Noise Floor
    discovery_results:
      name: Mesh Discovery Replies
    neighbors:
      name: Mesh Neighbor Repeaters

text_sensor:
  - platform: meshcore
    meshcore_id: mesh_hub
    last_message:
      name: Mesh Last Channel Message
    neighbor_summary:
      name: Mesh Direct Neighbors
    discovery_summary:
      name: Mesh Discovery Summary

switch:
  - platform: template
    name: Mesh Forwarding
    restore_mode: ALWAYS_ON
    lambda: return id(mesh_hub).forwarding_enabled();
    turn_on_action:
      - lambda: id(mesh_hub).set_forwarding_enabled(true);
    turn_off_action:
      - lambda: id(mesh_hub).set_forwarding_enabled(false);

button:
  - platform: template
    name: Discover Nearby Repeaters
    icon: mdi:radar
    on_press:
      - lambda: id(mesh_hub).discover_repeaters();
  - platform: template
    name: Mesh Advert
    on_press:
      - meshcore.send_self_advert:
          id: mesh_hub
  - platform: template
    name: Mesh Hello
    on_press:
      - meshcore.send_text_message:
          id: mesh_hub
          channel: MyPrivateChannel
          text: "Hello from ESPHome"
```

`battery_voltage` is also available with appropriate battery hardware. RSSI/SNR are from the last accepted channel message, not every transit packet. Counters are since radio start; Forward Allowed/Denied count policy decisions, not successful RF retransmissions. Airtime is in seconds, duty cycle is the previous roughly 60-second interval. Direct neighbors are up to 32 directly heard repeaters seen within the configured neighbor timeout (72 hours by default); the text summary is capped at 250 bytes, not a complete graph. Forwarding resets enabled on reboot; disabling it does not stop local chat or self-adverts.

The `meshcore.send_text_message` action supports templatable text and channel; `meshcore.send_message` is a legacy alias. `on_message` exposes channel, payload, RSSI and SNR to automations. Avoid exposing private channel text in logs or Home Assistant to unintended users.

### Sensor telemetry

Existing ESPHome sensor IDs may be referenced:

```yaml
meshcore:
  # Existing settings...
  telemetry:
    temperature: bme_temperature
    humidity: bme_humidity
    pressure: bme_pressure
```

CayenneLPP channel 1 contains available board voltage and MCU temperature. Channel 2 contains configured environmental values. Non-finite or unavailable readings are omitted. The TCP client and authenticated inbound remote RF session can request telemetry. No unauthenticated weather broadcast is performed by this feature. Use a private channel/automation if you want periodic weather messages.

### Keep newly discovered contacts on the TCP client

Set `meshcore.tcp_companion.contact_cache_only: true` to stop signed adverts from adding or replacing device contacts. Valid named adverts for unknown identities are reported with the standard `0x8a` contact push while a TCP client is connected and has started its session. There is no replay of unknown adverts received while disconnected. Existing contacts continue to receive advert updates, and explicit imports work up to 256 contacts without evicting another record. Keep regular DM peers on the device so it can decrypt and queue their messages while the client is offline.

With mc-webui 2.20.2, enable manual contact approval in the contact settings so the NAS treats unknown pushes as cache entries. “Push to Device” explicitly adds the selected contact. “Move to Cache” expects an existing NAS record and attempts device removal, but this version can report success without checking the device's reply. Verify the device list after a refresh before relying on a move. The firmware refuses removal while the contact has unread DMs or an active remote request. No bulk migration is needed to enable the option.

## Test and troubleshooting

See [docs/TESTING.md](docs/TESTING.md) for the build matrix, hardware acceptance checklist and rollback procedure. Report the exact commit, board, ESPHome version, radio, and sanitized logs. Do not share channel keys, login passwords, private identity, or personal location. RadioLib's GODMODE warning is expected for the pinned library's internal API access.

## License and credits

This modified fork is based on [blackax1/esphome-meshcore](https://github.com/blackax1/esphome-meshcore). It retains the original [AGPL-3.0 license](LICENSE), upstream notices and vendored [orlp/ed25519](https://github.com/orlp/ed25519) sources (see `libs/ed25519/src/license.txt`). MeshCore and RadioLib are separate upstream projects; see their repositories and license files for their respective terms. This fork includes modifications dated November 2026. No warranty; verify the firmware and comply with local radio rules.

### Advert scheduling and receive diagnostics

Repeaters send a local zero-hop advert on boot, not a multi-hop flood. The independent periodic schedules start at radio readiness and restart after reboot; manual adverts reset the corresponding timer. The legacy `advert_interval` remains an explicit flood interval override, so migrate old 30min settings to the new keys. Periodic intervals are limited to 30 days; neighbor timeout is 60 seconds to 30 days. Neighbors are observed in RAM, limited to 32 directly heard repeaters, and cleared on restart. The summary shows elapsed time since last heard, not wall-clock timestamps. The new RX advert/channel/direct counters count accepted callbacks (direct counts plain messages), radio RX counters come from RadioLib's wrapper, and self-advert TX counters count queued packets, not successful over-air delivery. All counters reset on restart. Use short intervals only in isolated RF tests, not on the public mesh.

### Active nearby-node discovery

The optional HA button above sends a standard MeshCore v1.17.1 zero-hop repeater discovery request, not a flood or frequency sweep. Native TCP command 55 accepts standard discovery requests (full/prefix-only key, filter and optional since); all received control frames that fit the companion frame are returned via push 0x8e, with scan matching left to the application. App UI support still requires real client verification. HA scans are limited to one per minute; app scans can restart after five seconds. 60-second response window, at most 32 distinct results. An enabled repeater replies to local requests at most once per 30 seconds, with random delay, including incremental requests whose since timestamp is not newer than the boot-local discovery modification timestamp. No automatic scans. Results show key prefix, local RSSI, local SNR and remote-reported SNR; remote RSSI is not in the protocol. Full repeater-key responses also appear in the neighbor observation list, marked unverified; prefix-only replies remain in scan results. Discovery replies are unsigned, do not add trusted contacts or authorize remote access. Names require a previously known identity; signed adverts remain the trusted contact source. HA results are reset on next scan or reboot; summaries are capped at 250 bytes, full per-reply details are in logs. Zero replies are not proof that no RF neighbors exist.

### Radio receive diagnostics

Radio counters are explicitly reset at startup to fix the uninitialized upstream `n_recv_errors`. Optional diagnostic sensors classify actual nonzero RadioLib return values from `readData` and no-argument `startReceive`: CRC (-7), header (-24), SPI command timeout/invalid/failed (-705/-706/-707), other errors. RX start errors are an overlapping subset, not an extra class. The existing `radio_rx_errors` counts failed packet reads only; it need not equal the sum of all classified errors if receive startup fails. Header IRQs that do not produce a RadioLib error return are not counted. Last error is 0 until the first failure; last error uptime is unknown until then (seconds since ESP boot, wraps with millis). Logs include uptime in ms and are limited to one warning per five seconds; intervening errors are counted and the number suppressed is logged with the next warning. HA statistics update every minute. The RF profile and receive state machine are unchanged.

### Passive SX1262 RF monitor

The optional sensors in `examples/tcp-companion.yaml` report observed preamble, sync, valid header, bad header, CRC error and RX-done IRQ assertions, not exact packet counts. The monitor reads existing IRQ flags at most every 20 ms while receiving and observes upstream reads/clears. It does not acknowledge IRQs itself; DIO1 stays RX-done-only. Sync IRQ can be unavailable in LoRa mode, so zero sync IRQs do not disprove sync reception. Short/repeated assertions between observations can be missed. Instantaneous in-band RSSI is sampled every 100 ms while receiving; last and highest sampled values per 10 s are published (not a spectrum measurement). Register text reports actual readback of sync, RX gain, IQ config and raw RF frequency register bytes, alongside configured nominal frequency/BW/SF/CR; this is not an oscillator calibration. No frequency sweep: retuning the only radio would interrupt repeater service and risks corrupting dispatcher state. SX1276 retains existing RX diagnostics; SX1262-only monitor entities will not publish on SX1276. No automatic transmission or frequency change.

### Experimental OTA-safe reference RX test

This development branch keeps ESPHome Wi-Fi/API/OTA and the existing radio boot initialization unchanged. The SX1262 reference test calls upstream `CustomSX1262::startReceive()` instead of the monitor's RX override, calculates software channel-activity timeouts using upstream `calcMaxPacketMillis()`, and suspends the extra diagnostic SPI polls and register readback. It is not a standalone official MeshCore firmware. No frequency, bandwidth, SF, CR, RF-switch or power changes are made.

Use the optional buttons and binary sensor in `examples/tcp-companion.yaml` (adapt the component ID to your existing YAML). The test requests a transition at a quiet RX boundary, avoids an active TX or detected receive/interrupt, and may discard one RF packet if one starts during the transition. The actual active state, not the button press, indicates the switch succeeded. Reference mode expires 10 minutes after the request; restoration waits for a quiet RX boundary. Reboot always restores normal mode. Raw IRQ/RSSI/register monitor sensors retain their last published values during reference RX; compare deltas of the usual radio RX packet/error and accepted advert counters instead. Do not use stale monitor readings as live data.

Before flashing, pin the existing working commit, keep the full working YAML and secrets and a known-good OTA binary if available. Preserve all Wi-Fi/API/OTA settings, board pins, identity and sensor config. Compile the exact target first and ensure OTA connectivity and physical recovery arrangements. No automatic deployment is performed; ESPHome safe mode is not a guaranteed firmware rollback.

Test plan:
1. Record normal-mode RX/TX and advert counts, receive a known local Cardputer packet, and verify Home Assistant still responds.
2. Start reference RX and verify the active sensor and log. Repeat the same local test and record raw RX deltas for 10 minutes, keeping the radio profile, antenna and location unchanged.
3. Confirm the active sensor returns to false. Compare external RX counts over comparable observation periods; absence of traffic does not alone prove a defect.
4. Send one manual zero-hop, unscoped flood or configured scoped flood advert using the distinct buttons. Wait at least 5 seconds between test adverts and avoid excessive flood traffic. Scoped adverts require an exact configured region and never retry as unscoped. All advertised counters indicate queueing, not over-air delivery.
5. Check the Analyzer with the public key prefix printed on boot, and match the exact timestamp. Compare the scoped flood to an unscoped flood only if the local network permits both.

Live RF-profile changes and frequency sweeps are deliberately not included: the single radio is shared with the dispatcher and changing parameters with queued packets could disrupt transit. Test alternate profiles only after the first A/B test, in a separate validated change or controlled offline window. Do not interpret successful OTA compilation as proven RF behavior.

### RX-only frequency and spreading factor diagnostics

The optional Home Assistant controls in `examples/tcp-companion.yaml` allow a two-minute manual profile test (SF7/SF8, integer offset −20…+20 kHz relative to configured frequency, RX boost on/off), or a nine-step sweep at the selected SF and boost, 45 seconds per step: 0, −5, +5, −10, +10, −15, +15, −20, +20 kHz. Total sweep duration 6 min 45 s plus transitions. BW, CR, antenna switch and TX power remain unchanged. SF7 is a diagnostic variant, not a claim about the region's actual profile.

Requests are rejected during reference mode, discovery or another test. Start waits up to 15 seconds for an empty outbound queue and idle reception. During the test, MeshCore dispatcher and TCP Companion processing are paused; the radio wrapper consumes raw RX packets only, with a separate TX interlock. No forwarding, ACKs, adverts or chat transmission. Home Assistant API, weather sensors and OTA continue; usual MeshCore counters/monitor entities may be stale until normal service resumes. Raw receive/error counters include test packets; MeshCore accepted-message counts do not. The RF test summary shows active setting and last completed step; every step result (raw RX/errors, observed preamble/header/CRC IRQs and best packet RSSI/SNR) is logged. IRQ counts are observations, not packet counts; best RSSI and SNR may belong to different packets. No payloads logged by the test. A valid raw LoRa frame is not proof that it belongs to MeshCore.

On stop, timeout or setting failure, restore configured frequency and SF plus the pre-test boost setting, checking RadioLib return codes and RX re-arm. If restoration fails, keep TX locked and retry every two seconds; HA and OTA remain available. The RAM-only test is cleared on restart. A quiet transition can lose a packet; a retuned station does not provide mesh transit. This is a receive scan, not a calibrated TCXO measurement or spectrum analyzer. Equal observation windows and controlled Cardputer packets are essential for meaningful comparison. Sparse public traffic can produce zeros at every offset; use a nearby transmitter with known settings to validate the test, without repetitive public flood adverts. Exact local YAML compilation and hardware verification required before OTA.

### External RF switch A/B (SX1262, two external switch pins)

The RF Switch AB button runs two 120-second receive-only windows: A uses the configured RF switch mapping; B swaps the mapping. Frequency, SF, BW, CR and the gain setting read at test start stay the same. The dispatcher and companion TCP service are paused for both windows and the wrapper TX interlock remains asserted. The mapping is changed only after standby, both GPIOs low, and checked by GPIO readback after RX re-arm. GPIO readback confirms ESP GPIO levels, not the external RF switch's actual RF path. Per-packet RSSI/SNR and both step results are logged. HA summary holds the current phase or last completed result. Stop uses the existing RF Test Stop button. Restoration always reinstalls the configured mapping and RF profile, checks RX re-arm and GPIO levels, then unlocks TX. On restoration failure TX remains locked and retries continue as with the other RF tests. No permanent mapping change; reboot uses YAML configuration. Unsupported boards or busy tests reject the request. Send comparable private test frames from a fixed transmitter position in each phase; no TX from the station during A/B. A stronger RX path is evidence for the correct mapping, but TX path and public mesh connectivity need separate validation after any permanent change. Build and hardware tests are required before installation.

### Arduino reset diagnostics

The ESP32 component records lightweight scoped breadcrumbs in RTC no-init memory during normal execution. After a panic or watchdog reset, `crash_summary` (optional under the existing `text_sensor: - platform: meshcore` entry) reports the prior active stage, numeric detail, prior uptime, last TCP opcode, last advert/discovery operation (0=local advert or HA scan, 1=flood advert or app scan), and last RX metadata (hex type/hash-size/hops). The report is also logged during setup/config dump and republished with stats. No panic handler hooks, flash writes, keys, messages or packet bytes. RTC retention is best effort; power loss or memory corruption can invalidate it. The active stage is a last-known execution marker, not a decoded backtrace or proof that this task caused the panic. A normal subsequent reboot replaces the report. Keep the ESPHome debug reset_reason sensor alongside it. No RF/protocol/identity configuration changes.
