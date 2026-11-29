# Security

This is experimental firmware. Do not expose the native TCP Companion port to the Internet. It is plaintext and does not authenticate the application cryptographically; a source IPv4 allowlist is only a network filter. Restrict access using a firewall and a trusted LAN or VPN. The client receives channel keys and can send messages and, if enabled, edit app-owned channels. Incoming RF read-only administration has a separate password and is never authorized merely by contact discovery. Use a unique random 12–15 character ASCII password for upstream clients; keep it in ESPHome secrets.

Channel keys, identity material, contacts and optionally unread messages can exist in ESP32 NVS or firmware flash. Physical access and backups must be trusted. Do not publish secrets, full private message logs, or personal coordinates. Public and hashtag channels are not private. Do not use them for sensitive telemetry. The application scope is routing policy, not encryption or an authorization boundary. The underlying MeshCore wire protocol is not a replacement for a modern end-to-end secure messaging system.

Report vulnerabilities privately via GitHub private vulnerability reporting if enabled, or privately contact the repository owner through their GitHub profile. Include affected commit, reproducible conditions and sanitized logs. Do not post exploitable details or secrets publicly.

The implementation is provided without warranty under AGPL-3.0. Do not deploy unattended until your own hardware and interoperability tests pass.
