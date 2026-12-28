"""RYSE SmartShade cover for ESPHome.

Talks to the shade directly over BLE from the ESP32 (not as a Bluetooth proxy),
so the ESP32 itself pairs, bonds and encrypts the link the way the shade requires.
"""

import esphome.codegen as cg
from esphome.components import ble_client, cover, sensor, text_sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_BATTERY,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_PERCENT,
)

DEPENDENCIES = ["ble_client"]
AUTO_LOAD = ["sensor", "text_sensor"]
CODEOWNERS = []

CONF_INVERT_POSITION = "invert_position"
CONF_PAIRING_TIMEOUT = "pairing_timeout"
CONF_RETRY_DELAY = "retry_delay"
CONF_CLOSED_THRESHOLD = "closed_threshold"
CONF_FIRMWARE_VERSION = "firmware_version"
CONF_BATTERY_LEVEL = "battery_level"
CONF_BATTERY_INTERVAL = "battery_interval"

ryse_ns = cg.esphome_ns.namespace("ryse_shade")
RyseShade = ryse_ns.class_(
    "RyseShade", cover.Cover, ble_client.BLEClientNode, cg.Component
)

CONFIG_SCHEMA = (
    cover.cover_schema(RyseShade, device_class="shade")
    .extend(
        {
            cv.Optional(CONF_INVERT_POSITION, default=False): cv.boolean,
            cv.Optional(
                CONF_PAIRING_TIMEOUT, default="30s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(
                CONF_RETRY_DELAY, default="10s"
            ): cv.positive_time_period_milliseconds,
            # Report the shade as fully closed when it is less than this % open
            cv.Optional(CONF_CLOSED_THRESHOLD, default="0%"): cv.percentage,
            # Firmware version, requested with the RYSE device-info command (as the phone app does)
            cv.Optional(CONF_FIRMWARE_VERSION): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:chip"
            ),
            # Battery %, from the shade's reply to the device-info request
            cv.Optional(CONF_BATTERY_LEVEL): sensor.sensor_schema(
                unit_of_measurement=UNIT_PERCENT,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_BATTERY,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            # How often to ask for the battery level while connected
            cv.Optional(
                CONF_BATTERY_INTERVAL, default="6h"
            ): cv.All(cv.positive_time_period_milliseconds, cv.Range(min=cv.TimePeriod(minutes=5))),
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    cg.add_define("USE_ESP32_BLE_UUID")
    var = await ble_client.new_ble_node_component(config)
    await cover.register_cover(var, config)
    cg.add(var.set_invert_position(config[CONF_INVERT_POSITION]))
    cg.add(var.set_pairing_timeout(config[CONF_PAIRING_TIMEOUT].total_milliseconds))
    cg.add(var.set_retry_delay(config[CONF_RETRY_DELAY].total_milliseconds))
    cg.add(var.set_closed_threshold(int(round(config[CONF_CLOSED_THRESHOLD] * 100))))
    if CONF_FIRMWARE_VERSION in config:
        sens = await text_sensor.new_text_sensor(config[CONF_FIRMWARE_VERSION])
        cg.add(var.set_firmware_sensor(sens))
    if CONF_BATTERY_LEVEL in config:
        sens = await sensor.new_sensor(config[CONF_BATTERY_LEVEL])
        cg.add(var.set_battery_sensor(sens))
    cg.add(var.set_battery_interval(config[CONF_BATTERY_INTERVAL].total_milliseconds))
