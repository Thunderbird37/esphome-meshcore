#pragma once
// MeshCore ESP32Board and CommonRadioPrefs expect firmware-owned board globals.
// ESPHome owns the radio and sensor lifecycle instead.
#include <helpers/radiolib/RadioLibWrappers.h>
#include <helpers/SensorManager.h>

namespace esphome_meshcore_compat {
struct RadioDriver {
  RadioLibWrapper *wrapper = nullptr;
  void powerOff() {
    if (wrapper != nullptr) wrapper->powerOff();
  }
  // Compatibility for upstream CommonRadioPrefs; this component does not
  // instantiate that CLI or expose its write commands.
  bool setRxBoostedGainMode(bool enabled) {
    return wrapper != nullptr && wrapper->setRxBoostedGainMode(enabled);
  }
  void setTxPower(int8_t dbm) {
    if (wrapper != nullptr) wrapper->setTxPower(dbm);
  }
};
inline RadioDriver radio_driver;
// No MeshCore GPS provider: weather sensors are owned by ESPHome.
inline SensorManager sensors;
}
using esphome_meshcore_compat::radio_driver;
using esphome_meshcore_compat::sensors;
