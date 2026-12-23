#pragma once

// Wire helpers for the MeshCore v1 broker and packed RF path format.
// No ESPHome dependencies: exercised by the host-side regression tests.
#include <cstddef>
#include <cstdint>
#include <string>

namespace esphome::meshcore::observer_wire {

inline std::string hex(const uint8_t *p, size_t n, bool upper = true) {
  const char *digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
  std::string out;
  out.reserve(n * 2);
  for (size_t i = 0; i < n; ++i) {
    out += digits[p[i] >> 4];
    out += digits[p[i] & 15];
  }
  return out;
}

inline std::string b64url(const std::string &in) {
  static constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
  std::string out;
  out.reserve((in.size() * 4 + 2) / 3);
  uint32_t bits = 0;
  unsigned count = 0;
  for (unsigned char c : in) {
    bits = (bits << 8) | c;
    count += 8;
    while (count >= 6) {
      count -= 6;
      out += alphabet[(bits >> count) & 63U];
    }
  }
  if (count) out += alphabet[(bits << (6 - count)) & 63U];
  return out;
}

inline std::string quote(const std::string &in) {
  std::string out = "\"";
  for (unsigned char c : in) {
    if (c == '"' || c == '\\') { out += '\\'; out += char(c); }
    else if (c < 32) { out += "\\u00"; out += hex(&c, 1, false); }
    else out += char(c);
  }
  return out + "\"";
}

// MeshCore brokers use a JWT-style token, NOT standard JWS EdDSA encoding:
// header alg=Ed25519, base64url header/payload and a lowercase HEX signature.
template<class Sign>
std::string token(const std::string &pubkey, const std::string &aud, uint32_t now, Sign sign) {
  const std::string payload = "{\"publicKey\":" + quote(pubkey) +
      ",\"aud\":" + quote(aud) + ",\"iat\":" + std::to_string(now) +
      ",\"exp\":" + std::to_string(uint64_t(now) + 3600U) + "}";
  const std::string input = b64url("{\"alg\":\"Ed25519\",\"typ\":\"JWT\"}") +
      "." + b64url(payload);
  uint8_t sig[64]{};
  sign(sig, reinterpret_cast<const uint8_t *>(input.data()), input.size());
  return input + "." + hex(sig, sizeof(sig), false);
}

struct Frame {
  uint8_t type{0}, route{0}, width{0}, count{0};
  size_t path_offset{0}, payload_offset{0}, payload_len{0};
};

// Validate all offsets before calling upstream Packet::readFrom().
inline bool parse(const uint8_t *raw, size_t len, Frame &f) {
  if (!raw || len < 2 || len > 255 || (raw[0] >> 6) != 0) return false;
  f.route = raw[0] & 3;
  f.type = (raw[0] >> 2) & 15;
  size_t pos = (f.route == 0 || f.route == 3) ? 5 : 1;
  if (pos >= len) return false;
  const uint8_t packed = raw[pos++];
  f.width = (packed >> 6) + 1;
  f.count = packed & 63;
  const size_t path_len = size_t(f.width) * f.count;
  if (f.width > 3 || path_len > 64 || path_len >= len - pos) return false;
  f.path_offset = pos;
  f.payload_offset = pos + path_len;
  f.payload_len = len - f.payload_offset;
  return f.payload_len <= 184;
}

}  // namespace esphome::meshcore::observer_wire
