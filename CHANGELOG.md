# Changelog

## Unreleased — December 2026

- Publish reference-compatible online observer hardware stats and a single local reannouncement after initial MQTT connection; preserve identity and RF settings. Omit unconfigured battery and stale offline counters.

- Upgrade the MeshCore core library to `companion-v1.19.0` and match upstream RadioLib 7.8.1. Extend the ESPHome target compatibility shim for CommonRadioPrefs without enabling its CLI. Upstream core ACK timing, ciphertext validation, CRC handling and flood policy changes are inherited; standalone repeater/companion role features are not automatically imported. No intentional changes to component-owned identity, NVS formats, TCP permissions, or YAML RF settings. CI and hardware/OTA verification required.

## Unreleased — November 2026

- Pin MeshCore and RadioLib compatibility; add ESP32 PlatformIO/Arduino compatibility shim and external RF-switch configuration.
- Introduce nonblocking radio startup, correct packet ownership and validate chat payloads before publishing.
- Repeater limits, regional allowlist, loop checking, airtime budgeting, HA diagnostics and forwarding switch.
- Optional native TCP companion, regional channel scopes, automatic hashtag keys, persistent app-owned slots, contacts, direct chat, outgoing repeater requests, read-only inbound status/telemetry/neighbor responses, opt-in unread inbox persistence and HA neighbor summary.
- Public configuration examples, security notes, build workflow and RF acceptance checklist.

Earlier TCP onboarding and channel listing were verified on a single device. New functionality requires full build and hardware validation; this is not a stable release.

- Separate zero-hop (4h) and flood (48h) schedules, local-only boot advert, configurable neighbor lifetime (72h), last-heard age, raw radio RX/error and accepted advert/chat diagnostics; preserve legacy explicit flood interval alias. Fix sample forwarding switch startup mode.

- Standard zero-hop nearby-node discovery via TCP and HA, rate-limited repeater replies, bounded scan results with local RSSI and both SNR directions, unverified neighbor observations. App and RF acceptance pending.

- Initialize upstream radio error statistics and expose classified RadioLib RX failures, last code and uptime; no changes to RF settings.

- Add passive SX1262 IRQ observations, in-band RSSI sampling and register readback; no retuning or spectrum scan.
