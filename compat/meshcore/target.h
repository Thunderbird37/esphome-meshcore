#pragma once
// MeshCore v1.17.1 ESP32Board.cpp expects firmware-owned board globals.
// ESPHome owns the radio and sensor lifecycle instead.
#include <helpers/radiolib/RadioLibWrappers.h>
#include <helpers/SensorManager.h>

namespace esphome_meshcore_compat {
struct RadioDriver {
  RadioLibWrapper *wrapper = nullptr;
  void powerOff() {
    if (wrapper != nullptr) wrapper->powerOff();
  }
};
inline RadioDriver radio_driver;
// No MeshCore GPS provider: weather sensors are owned by ESPHome.
inline SensorManager sensors;
}
using esphome_meshcore_compat::radio_driver;
using esphome_meshcore_compat::sensors;
