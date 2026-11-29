# Changelog

## Unreleased — November 2026

- Pin MeshCore and RadioLib compatibility; add ESP32 PlatformIO/Arduino compatibility shim and external RF-switch configuration.
- Introduce nonblocking radio startup, correct packet ownership and validate chat payloads before publishing.
- Repeater limits, regional allowlist, loop checking, airtime budgeting, HA diagnostics and forwarding switch.
- Optional native TCP companion, regional channel scopes, automatic hashtag keys, persistent app-owned slots, contacts, direct chat, outgoing repeater requests, read-only inbound status/telemetry/neighbor responses, opt-in unread inbox persistence and HA neighbor summary.
- Public configuration examples, security notes, build workflow and RF acceptance checklist.

Earlier TCP onboarding and channel listing were verified on a single device. New functionality requires full build and hardware validation; this is not a stable release.
