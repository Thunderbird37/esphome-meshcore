"""sensor platform for the meshcore hub.

Optional sub-sensors:
  rssi             - dBm of the last received packet
  snr              - dB of the last received packet
  battery_voltage  - reported via mesh::MainBoard::getBattMilliVolts()
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_BATTERY_VOLTAGE,
    CONF_ID,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    DEVICE_CLASS_VOLTAGE,
    STATE_CLASS_MEASUREMENT,
    UNIT_DECIBEL,
    UNIT_DECIBEL_MILLIWATT,
    UNIT_VOLT,
)

from .. import MeshCoreComponent, meshcore_ns

CONF_MESHCORE_ID = "meshcore_id"
CONF_RSSI = "rssi"
CONF_SNR = "snr"

DEPENDENCIES = ["meshcore"]

MeshCoreSensorBundle = meshcore_ns.class_("MeshCoreSensorBundle", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MeshCoreSensorBundle),
        cv.GenerateID(CONF_MESHCORE_ID): cv.use_id(MeshCoreComponent),
        cv.Optional("rx_packets"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("rx_adverts"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("rx_channel_messages"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("rx_direct_messages"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("tx_zero_hop_adverts_queued"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("tx_flood_adverts_queued"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_rx_packets"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_rx_errors"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_irq_preamble"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_irq_sync"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_irq_header_valid"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_irq_header_error"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_irq_crc_error"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_irq_rx_done"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_current_rssi"): sensor.sensor_schema(unit_of_measurement="dBm", accuracy_decimals=1, state_class=STATE_CLASS_MEASUREMENT),
        cv.Optional("radio_peak_rssi"): sensor.sensor_schema(unit_of_measurement="dBm", accuracy_decimals=1, state_class=STATE_CLASS_MEASUREMENT),
        cv.Optional("radio_crc_errors"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_header_errors"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_spi_errors"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_other_errors"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_rx_start_errors"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("radio_last_error"): sensor.sensor_schema(accuracy_decimals=0),
        cv.Optional("radio_last_error_uptime"): sensor.sensor_schema(accuracy_decimals=0, unit_of_measurement="s"),
        cv.Optional("tx_packets"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("forward_allowed"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("forward_denied"): sensor.sensor_schema(accuracy_decimals=0, state_class="total_increasing"),
        cv.Optional("tx_airtime"): sensor.sensor_schema(unit_of_measurement="s", accuracy_decimals=2, state_class="total_increasing"),
        cv.Optional("rx_airtime"): sensor.sensor_schema(unit_of_measurement="s", accuracy_decimals=2, state_class="total_increasing"),
        cv.Optional("noise_floor"): sensor.sensor_schema(unit_of_measurement="dBm", accuracy_decimals=0, state_class=STATE_CLASS_MEASUREMENT),
        cv.Optional("discovery_results"): sensor.sensor_schema(accuracy_decimals=0, state_class=STATE_CLASS_MEASUREMENT, icon="mdi:radar"),
        cv.Optional("neighbors"): sensor.sensor_schema(accuracy_decimals=0, state_class=STATE_CLASS_MEASUREMENT),
        cv.Optional("tx_duty_cycle"): sensor.sensor_schema(unit_of_measurement="%", accuracy_decimals=2, state_class=STATE_CLASS_MEASUREMENT),
        cv.Optional(CONF_RSSI): sensor.sensor_schema(
            unit_of_measurement=UNIT_DECIBEL_MILLIWATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_SNR): sensor.sensor_schema(
            unit_of_measurement=UNIT_DECIBEL,
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BATTERY_VOLTAGE): sensor.sensor_schema(
            unit_of_measurement=UNIT_VOLT,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_VOLTAGE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    parent = await cg.get_variable(config[CONF_MESHCORE_ID])
    cg.add(parent.set_sensor_bundle(var))

    if rssi := config.get(CONF_RSSI):
        cg.add(var.set_rssi_sensor(await sensor.new_sensor(rssi)))
    if snr := config.get(CONF_SNR):
        cg.add(var.set_snr_sensor(await sensor.new_sensor(snr)))
    if batt := config.get(CONF_BATTERY_VOLTAGE):
        cg.add(var.set_battery_sensor(await sensor.new_sensor(batt)))

    if value := config.get("rx_packets"):
        cg.add(var.set_rx_packets_sensor(await sensor.new_sensor(value)))
    if value := config.get("rx_adverts"):
        cg.add(var.set_rx_adverts_sensor(await sensor.new_sensor(value)))
    if value := config.get("rx_channel_messages"):
        cg.add(var.set_rx_channel_messages_sensor(await sensor.new_sensor(value)))
    if value := config.get("rx_direct_messages"):
        cg.add(var.set_rx_direct_messages_sensor(await sensor.new_sensor(value)))
    if value := config.get("tx_zero_hop_adverts_queued"):
        cg.add(var.set_tx_zero_hop_adverts_queued_sensor(await sensor.new_sensor(value)))
    if value := config.get("tx_flood_adverts_queued"):
        cg.add(var.set_tx_flood_adverts_queued_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_rx_packets"):
        cg.add(var.set_radio_rx_packets_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_rx_errors"):
        cg.add(var.set_radio_rx_errors_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_crc_errors"):
        cg.add(var.set_radio_crc_errors_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_header_errors"):
        cg.add(var.set_radio_header_errors_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_spi_errors"):
        cg.add(var.set_radio_spi_errors_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_other_errors"):
        cg.add(var.set_radio_other_errors_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_rx_start_errors"):
        cg.add(var.set_radio_rx_start_errors_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_last_error"):
        cg.add(var.set_radio_last_error_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_last_error_uptime"):
        cg.add(var.set_radio_last_error_uptime_sensor(await sensor.new_sensor(value)))
    if value := config.get("tx_packets"):
        cg.add(var.set_tx_packets_sensor(await sensor.new_sensor(value)))
    if value := config.get("forward_allowed"):
        cg.add(var.set_forward_allowed_sensor(await sensor.new_sensor(value)))
    if value := config.get("forward_denied"):
        cg.add(var.set_forward_denied_sensor(await sensor.new_sensor(value)))
    if value := config.get("tx_airtime"):
        cg.add(var.set_tx_airtime_sensor(await sensor.new_sensor(value)))
    if value := config.get("rx_airtime"):
        cg.add(var.set_rx_airtime_sensor(await sensor.new_sensor(value)))
    if value := config.get("noise_floor"):
        cg.add(var.set_noise_floor_sensor(await sensor.new_sensor(value)))
    if value := config.get("neighbors"):
        cg.add(var.set_neighbors_sensor(await sensor.new_sensor(value)))
    if value := config.get("tx_duty_cycle"):
        cg.add(var.set_tx_duty_cycle_sensor(await sensor.new_sensor(value)))

    if value := config.get("discovery_results"):
        cg.add(var.set_discovery_results_sensor(await sensor.new_sensor(value)))

    if value := config.get("radio_irq_preamble"):
        cg.add(var.set_radio_irq_preamble_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_irq_sync"):
        cg.add(var.set_radio_irq_sync_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_irq_header_valid"):
        cg.add(var.set_radio_irq_header_valid_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_irq_header_error"):
        cg.add(var.set_radio_irq_header_error_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_irq_crc_error"):
        cg.add(var.set_radio_irq_crc_error_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_irq_rx_done"):
        cg.add(var.set_radio_irq_rx_done_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_current_rssi"):
        cg.add(var.set_radio_current_rssi_sensor(await sensor.new_sensor(value)))
    if value := config.get("radio_peak_rssi"):
        cg.add(var.set_radio_peak_rssi_sensor(await sensor.new_sensor(value)))
