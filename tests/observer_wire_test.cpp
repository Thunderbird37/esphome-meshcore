#include "../components/meshcore/observer_wire.h"
#include <cassert>
#include <cstring>
#include <iostream>

using namespace esphome::meshcore::observer_wire;

int main() {
  assert(b64url("") == "");
  assert(b64url("f") == "Zg");
  assert(b64url("fo") == "Zm8");
  assert(b64url("foo") == "Zm9v");
  assert(b64url(std::string("\xfb\xff", 2)) == "-_8");
  assert(quote("a\"\\\n") == "\"a\\\"\\\\\\u000a\"");
  const uint8_t bytes[] = {0xAB, 0xCD, 0x01};
  assert(hex(bytes, 3) == "ABCD01");
  assert(hex(bytes, 3, false) == "abcd01");

  const std::string pk(64, 'A');
  bool signed_input = false;
  const auto jwt = token(pk, "mqtt.example.org", 1800000000U,
      [&](uint8_t *sig, const uint8_t *data, size_t n) {
        const std::string expected = b64url("{\"alg\":\"Ed25519\",\"typ\":\"JWT\"}") +
            "." + b64url("{\"publicKey\":\"" + pk + "\",\"aud\":\"mqtt.example.org\",\"iat\":1800000000,\"exp\":1800003600}");
        assert(std::string(reinterpret_cast<const char *>(data), n) == expected);
        memset(sig, 0xab, 64);
        signed_input = true;
      });
  assert(signed_input && jwt.substr(jwt.rfind('.') + 1) == hex(
      reinterpret_cast<const uint8_t *>(std::string(64, char(0xab)).data()), 64, false));

  Frame f;
  const uint8_t flood[] = {0x15, 0x42, 0x12, 0x34, 0x56, 0x78, 0xFF};
  assert(parse(flood, sizeof(flood), f));
  assert(f.type == 5 && f.route == 1 && f.width == 2 && f.count == 2 && f.payload_offset == 6);
  const uint8_t scoped[] = {0x03, 1, 2, 3, 4, 0x81, 0xaa, 0xbb, 0xcc, 0xdd};
  assert(parse(scoped, sizeof(scoped), f) && f.width == 3 && f.count == 1 && f.payload_len == 1);
  assert(!parse(scoped, 5, f));
  const uint8_t bad_width[] = {0x01, 0xC0, 0xFF};
  assert(!parse(bad_width, sizeof(bad_width), f));
  const uint8_t bad_length[] = {0x01, 0x42, 0xFF};
  assert(!parse(bad_length, sizeof(bad_length), f));
  std::cout << "Observer wire tests passed\n";
}
