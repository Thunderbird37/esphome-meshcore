# Build and acceptance tests

The development baseline is ESPHome 2026.11.1, ESP32 Arduino + PlatformIO, MeshCore companion-v1.17.1. The latest code has not completed a full firmware build or hardware acceptance at the time of writing. The prior TCP handshake and configured-channel listing were verified on one installation. Do not interpret a successful YAML validation as RF interoperability.

## Build locally

Clone the repository, create a local secrets.yaml with dummy values for compile-only tests, and install ESPHome 2026.11.1. Examples under examples/ resolve the component from the parent directory; the root example resolves it from the checkout. Each examples/ configuration reads secrets from its own directory.

```sh
python -m pip install esphome==2026.11.1
esphome config example.yaml
esphome compile example.yaml
esphome config examples/tcp-companion.yaml
esphome compile examples/tcp-companion.yaml
esphome compile examples/sx1276.yaml
```

Do not flash the compile-only configurations unchanged. Adjust board, power, frequency, antenna and regional routing policy. Never test transmitting with no antenna. The CI workflow compiles the examples without deploying anything.

## Hardware acceptance checklist

- Boot and OTA: normal ESPHome API/HA connection, valid weather sensors, Mesh ready YES, no watchdog or heap decline.
- TCP disabled by default; unexpected source IPv4 rejected; allowed client can reconnect after Wi-Fi outage and idle timeout.
- App onboarding: confirm YAML name/radio/GPS, list 16 slots, correct Public slot 0 and configured private channels; no channel key appears in debug logs.
- App-owned channel: create a private or hashtag channel, exchange messages, reboot and verify the same slot and key. Try changing a YAML-owned slot; the firmware must refuse. Deleting an app-owned channel must not leak old queued messages.
- Channel TX/RX: exchange short text, UTF-8 text, invalid/binary input; Home Assistant must stay connected. Verify scope bits and hop limits with a second RF node. Unknown scoped floods must not transit.
- Contacts: receive signed adverts, verify contact fields and reflash/reboot preservation; add/remove/reset path; fill table and verify bounded behavior.
- Direct messages: test both directions, ACK/path return, retries, prefix ambiguity and two distinct peers. Verify no forged/unknown contact gets inbound repeater privileges.
- Remote: authenticate against this node and an external repeater, request status/telemetry/neighbors; wrong passwords, replay, timeout, and unscoped/scoped behavior. Incoming write/CLI requests must remain denied. Outbound CLI/status results need independent interoperability verification.
- Rename regression: start with an existing persisted node and record its full public key, app channels, contact preferences and contacts. Upgrade with `storage_id` equal to its exact previous name and a different `node_name`; verify identical key, restored settings/channels/contacts, expected persisted inbox and new signed advert name. Reboot and repeat; verify old remote-login replay high-water is retained. A different nonexistent storage ID without a static key must refuse mesh initialization, not create another keypair. Legacy YAML without `storage_id` must preserve the original keys. To roll back to firmware lacking `storage_id`, restore the old node name and remove the option.
- Inbox: test offline queue, reconnect, optional persistence, slot changes, NVS full and abrupt power cut. Snapshot storage is not a lossless archive.
- HA: validate forwarding switch, diagnostics, direct-neighbor summary and sensor telemetry units. Confirm local chat remains available with forwarding disabled.
- RF: verify power, antenna, real airtime and regional legality; inspect actual transit counters on independent receiver, not only policy decisions.

## Rollback

Keep the previous working YAML and commit SHA. Before testing, export a backup of the device configuration and protect secrets. Change external_components source ref to the last known working SHA and rebuild/OTA. This does not clear NVS; do not erase flash or factory-reset unless explicitly intended, because identity, keys and messages can be lost. The previous observed working TCP onboarding/channels revision was 2e212a18a76ac6578827923bc190849b04f70ff4. Later app-owned channels may not appear in the older firmware. Do not publish private keys or NVS dumps.

Open an issue with sanitized ESPHome logs, exact commit SHA and hardware revision. RadioLib GODMODE warning itself is expected; compiler errors are not.

- Advert scheduling: on boot only local advert; independently verify local and flood timers in an isolated test, manual advert behavior, disabled periodic classes and wrap-safe retry. Verify that direct neighbor entries age out at the configured timeout and include elapsed last-heard time. Check raw radio RX/error counters and accepted advert/chat counters with a second radio.

- Active discovery: with another current MeshCore repeater, run the HA button and the app's nearby-node scan separately. Confirm standard control request and response, matched random tag, 60-second timeout, prefix/full-key handling, both SNR directions, unknown-node labels, no automatic trusted contact or remote privileges. Check no reply to scoped/invalid requests or while forwarding disabled, one response per 30 seconds and scan cooldown. Verify absence of responses is reported as zero rather than an error.

- Radio diagnostics: after cold boot confirm all counters zero; verify valid local packets increase radio RX packets without errors. In a controlled test with injected readData/startReceive error returns, check class counters, overlapping RX-start count, last error code/uptime and rate-limited logs. A missed hardware header IRQ is not a classified error. Compile both SX1262 and SX1276 configurations.

- SX1262 passive monitor: compare IRQ/RSSI before and during known Cardputer adverts; expect preamble/header/RX-done observations and valid packet count; verify sync/boost readbacks, unchanged two-way communication, no extra transmission, and SX1276 compile compatibility. IRQ counters are observations, not exact event counts.

- Reset breadcrumbs: compile Arduino SX1262 and SX1276; verify normal boot report and no RF changes. On a disposable test node only, induce a controlled panic/watchdog and confirm the next boot reports a valid stage and prior uptime through logs and the `crash_summary` text sensor; verify cold boot and deliberate reboot do not misreport a panic, and invalid RTC data yields no report. Check nested scopes restore the parent stage. No production crash trigger or automatic reboot is added.
