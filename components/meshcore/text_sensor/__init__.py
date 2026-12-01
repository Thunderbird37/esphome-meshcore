"""text_sensor platform for the meshcore hub.

Currently exposes a single `last_message` text sensor that gets the payload
of the most recently received CHANNEL packet (UTF-8).
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import CONF_ID

from .. import MeshCoreComponent, meshcore_ns

CONF_MESHCORE_ID = "meshcore_id"
CONF_LAST_MESSAGE = "last_message"

DEPENDENCIES = ["meshcore"]

MeshCoreTextSensor = meshcore_ns.class_("MeshCoreTextSensor", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MeshCoreTextSensor),
        cv.GenerateID(CONF_MESHCORE_ID): cv.use_id(MeshCoreComponent),
        cv.Optional(CONF_LAST_MESSAGE): text_sensor.text_sensor_schema(),
        cv.Optional("neighbor_summary"): text_sensor.text_sensor_schema(icon="mdi:access-point-network"),
        cv.Optional("discovery_summary"): text_sensor.text_sensor_schema(icon="mdi:radar"),
        cv.Optional("radio_registers"): text_sensor.text_sensor_schema(icon="mdi:chip"),
        cv.Optional("crash_summary"): text_sensor.text_sensor_schema(icon="mdi:alert-circle-outline"),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    parent = await cg.get_variable(config[CONF_MESHCORE_ID])
    cg.add(parent.set_last_message_sensor(var))

    if last := config.get(CONF_LAST_MESSAGE):
        sens = await text_sensor.new_text_sensor(last)
        cg.add(var.set_last_message(sens))

    if summary := config.get("neighbor_summary"):
        cg.add(var.set_neighbor_summary(await text_sensor.new_text_sensor(summary)))

    if summary := config.get("discovery_summary"):
        cg.add(var.set_discovery_summary(await text_sensor.new_text_sensor(summary)))

    if regs := config.get("radio_registers"):
        cg.add(var.set_radio_registers(await text_sensor.new_text_sensor(regs)))

    if crash := config.get("crash_summary"):
        cg.add(var.set_crash_summary(await text_sensor.new_text_sensor(crash)))
