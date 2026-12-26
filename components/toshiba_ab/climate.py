import inspect
import logging

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
import esphome.final_validate as fv
from esphome.components import button, climate, uart, binary_sensor, sensor, select, switch, text_sensor, template
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    CONF_SENSOR,
    CONF_SWITCH,
    CONF_BAUD_RATE,
    CONF_NUMBER,
    CONF_RX_PIN,
    CONF_TX_PIN,
    CONF_UPDATE_INTERVAL,
    CONF_MODE,
    CONF_FAN_MODE,
    CONF_SWING_MODE,
    CONF_TRIGGER_ID,
    CONF_UART_ID,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_PROBLEM,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
    UNIT_HOUR,
)
from esphome.core import CORE

DEPENDENCIES = ["uart"]
def AUTO_LOAD(config=None):
    # The button component is loaded only for monitor_scan and snapshot (a falsy config is a
    # tooling probe for the maximal set), so other configurations are unchanged.
    loads = ["climate", "binary_sensor", "sensor", "select", "switch", "text_sensor"]
    if not config or CONF_MONITOR_SCAN in config or CONF_SNAPSHOT in config:
        loads.append("button")
    return loads
CODEOWNERS = ["@muxa"]

toshiba_ab_ns = cg.esphome_ns.namespace("toshiba_ab")

CONF_CONNECTED = "connected"
CONF_WALL_MOUNTED_LOUVRE = "wall_mounted_louvre"
CONF_VENT = "vent"
CONF_READ_ONLY_SWITCH = "read_only_switch"
CONF_FAILED_CRCS = "failed_crcs"
CONF_NOISE_RATE = "noise_rate"
CONF_CRC_FAILURES_5MIN = "crc_failures_5min"
CONF_RX_ERROR_EVENTS = "rx_error_events"
CONF_RX_ERROR_EVENTS_TX = "rx_error_events_during_tx"
CONF_TX_ECHO_MISMATCHES = "tx_echo_mismatches"
CONF_INDOOR_UNIT_COUNT = "indoor_unit_count"
CONF_INDOOR_UNITS = "indoor_units"
CONF_REMOTE_COUNT = "remote_count"
CONF_REMOTE_ADDRESSES = "remote_addresses"
CONF_CURVE_SHIFT = "curve_shift"

CONF_ON_DATA_RECEIVED = "on_data_received"
CONF_MASTER = "master"
CONF_REMOTE = "remote"
CONF_COMMAND_MODE_READ = "command_mode_read"
CONF_COMMAND_MODE_WRITE = "command_mode_write"
CONF_FRAME_FORMAT = "frame_format"
CONF_HM_TRANSMIT_FRAMING = "hm_transmit_framing"
CONF_FILTER_FRAMES = "filter_frames"
CONF_FAN_LEVELS = "fan_levels"
CONF_PACKET_MIN_WAIT = "packet_min_wait"
CONF_AUTORESET_ERRORS = "autoreset_errors"
CONF_FRAME = "frame"

CONF_AUTONOMOUS = "autonomous"
CONF_ALWAYS_REPORT_TEMPERATURE = "always_report_temperature"
CONF_INTAKE_AIR_TEMPERATURE = "intake_air_temperature"
CONF_MONITOR_TEMPERATURE_UNIT = "monitor_temperature_unit"
CONF_MONITOR_CODE_TABLE = "monitor_code_table"
# MonitorUnit values in toshiba_ab.h.
MONITOR_UNITS = {"legacy": 0, "fahrenheit": 1, "celsius": 2}
CONF_SETTING_MODE = "setting_mode"
CONF_MONITOR_SCAN = "monitor_scan"
CONF_WATCH = "watch"
CONF_SNAPSHOT = "snapshot"
CONF_QUIET_TIME = "quiet_time"
CONF_MAX_PAUSE = "max_pause"
CONF_MEMORY_SCAN = "memory_scan"
CONF_BUTTON = "button"
CONF_STOP_BUTTON = "stop_button"
CONF_E8_BUTTON = "e8_button"
CONF_OUTDOOR_E8_BUTTON = "outdoor_e8_button"
E8_SCAN_BUTTONS = {CONF_E8_BUTTON: "E8", CONF_OUTDOOR_E8_BUTTON: "OUTDOOR_E8"}
CONF_PROGRESS = "progress"
CONF_REPLY_TIMEOUT = "reply_timeout"
CONF_SPACING = "spacing"
CONF_FIRST_CODE = "first_code"
CONF_LAST_CODE = "last_code"
CONF_INTAKE_AIR_VALID_RANGE = "intake_air_valid_range"
CONF_VALID_RANGE = "valid_range"
CONF_MIN = "min"
CONF_MAX = "max"


def _valid_range(default_min=None, default_max=None):
    def validate(value):
        value = cv.Schema(
            {
                cv.Optional(CONF_MIN, default=default_min): cv.Any(None, cv.float_),
                cv.Optional(CONF_MAX, default=default_max): cv.Any(None, cv.float_),
            }
        )(value)
        if value[CONF_MIN] is not None and value[CONF_MAX] is not None and value[CONF_MIN] > value[CONF_MAX]:
            raise cv.Invalid("min must not exceed max")
        return value

    return validate
CONF_SETTING_MODE_SETTLE_TIME = "setting_mode_settle_time"
CONF_RESTORE_POWER_AFTER_SETTING_MODE = "restore_power_after_setting_mode"
CONF_RESTORE_POWER_SWITCH = "restore_power_switch"
CONF_UNCOMMANDED_OFF_WINDOW = "uncommanded_off_window"
CONF_SETTING_MODE_HINT = "setting_mode_hint"
CONF_SETTING_MODE_HINT_STATUS = "setting_mode_hint_status"
CONF_READ_ONLY = "read_only"
_LOGGER = logging.getLogger(__name__)
CONF_COOL_MIN = "cool_min_temperature"
CONF_COOL_MAX = "cool_max_temperature"
CONF_HEAT_MIN = "heat_min_temperature"
CONF_HEAT_MAX = "heat_max_temperature"
CONF_ENFORCE_LIMITS = "enforce_setpoint_limits_on_status"
LIMIT_KEYS = (CONF_COOL_MIN, CONF_COOL_MAX, CONF_HEAT_MIN, CONF_HEAT_MAX)
CONF_FUNCTIONS = "functions"
CONF_NIGHT_OPERATION = "night_operation"
CONF_ENERGY_SAVING = "energy_saving"
CONF_SOFT_COOLING = "soft_cooling"
CONF_ENERGY_SAVING_PERCENT = "energy_saving_percent"
CONF_RESEND_INTERVAL = "resend_interval"
FUNCTION_INDEX = {CONF_NIGHT_OPERATION: 0, CONF_ENERGY_SAVING: 1, CONF_SOFT_COOLING: 2}


CONF_PING = "ping"

# Estia-specific sensors
CONF_OUTDOOR_TEMPERATURE = "outdoor_temperature"
CONF_DHW_SETPOINT = "dhw_setpoint"
CONF_ZONE1_SETPOINT = "zone1_setpoint"
CONF_ZONE2_SETPOINT = "zone2_setpoint"
CONF_TEMP1 = "temp1"
CONF_TEMP2 = "temp2"
CONF_TEMP3 = "temp3"
CONF_TEMP4 = "temp4"
CONF_TEMP5 = "temp5"
CONF_TEMP6 = "temp6"
CONF_COMPRESSOR_HOURS = "compressor_hours"
CONF_WATERPUMP_HOURS = "waterpump_hours"
CONF_BACKUP_HEATER_HOURS = "backup_heater_hours"
CONF_DEMAND = "demand"
CONF_DEMAND_ENABLED = "demand_enabled"
CONF_ZONE1_SWITCH = "zone1_switch"
CONF_DHW_BOOST = "dhw_boost"
CONF_ANTIBACTERIA = "antibacteria"
CONF_FROST_PROTECTION = "frost_protection"
CONF_NIGHT_SETBACK = "night_setback"
CONF_SILENT_MODE = "silent_mode"
CONF_ZONE1_WATER_TEMPERATURE = "zone1_water_temperature"
CONF_ZONE1_TARGET_TEMPERATURE = "zone1_target_temperature"
CONF_DHW_CURRENT_TEMPERATURE = "dhw_current_temperature"
CONF_COMPRESSOR_DISCHARGE_TEMPERATURE = "compressor_discharge_temperature"
CONF_CONDENSER_TEMPERATURE = "condenser_temperature"
CONF_WATER_INLET_TEMPERATURE = "water_inlet_temperature"
CONF_WATER_OUTLET_TEMPERATURE = "water_outlet_temperature"
CONF_WATER_HEATER_OUTLET_TEMPERATURE = "water_heater_outlet_temperature"
CONF_ZONE2_WATER_TEMPERATURE = "zone2_water_temperature"
CONF_SUCTION_TEMPERATURE = "suction_temperature"
CONF_OUTDOOR_COIL_TEMPERATURE = "outdoor_coil_temperature"
CONF_OUTDOOR_PIPE_TEMPERATURE = "outdoor_pipe_temperature"
CONF_LOW_PRESSURE = "low_pressure"
CONF_WATER_FLOW = "water_flow"
CONF_COMPRESSOR_FREQUENCY = "compressor_frequency"
CONF_FAN_SPEED = "fan_speed"
CONF_MIXING_VALVE_POSITION = "mixing_valve_position"
CONF_WATERPUMP_DUTY = "waterpump_duty"
CONF_DHW_COMPRESSOR_HOURS = "dhw_compressor_hours"
CONF_ZONE2_CLIMATE = "zone2_climate"
CONF_ZONE1_CLIMATE = "zone1_climate"
# Retained YAML aliases for the canonical DHW indicator names below.
CONF_HOTWATER_PUMP_HEATING = "hotwater_pump_heating"
CONF_HOTWATER_RESISTOR_HEATING = "hotwater_resistor_heating"
CONF_WATERPUMP_ACTIVE = "waterpump_active"
CONF_HEATING_COOLING_COMPRESSOR_ACTIVE = "heating_cooling_compressor_active"
CONF_HEATING_RESISTOR_ACTIVE = "heating_resistor_active"
CONF_DHW_COMPRESSOR_ACTIVE = "dhw_compressor_active"
CONF_DHW_RESISTOR_ACTIVE = "dhw_resistor_active"
CONF_HEATING_EXTERNAL_BOOSTER_ACTIVE = "heating_external_booster_active"
CONF_TEST_MODE_ACTIVE = "test_mode_active"
CONF_REMOTE_ERROR = "remote_error"
CONF_FAULT_CODE = "fault_code"
CONF_FAULT_ACTIVE = "fault_active"

#AC Sensors addresses

CONF_SENSORS = "sensors"
CONF_ADDRESS = "address"
CONF_SCALE = "scale"
CONF_INTERVAL = "interval"
CONF_SOURCE = "source"
CONF_FIRST_BYTE = "first_byte"
CONF_BYTE_COUNT = "byte_count"
# ReadSource names in toshiba_ab.h.
READ_SOURCES = {"monitor": "MONITOR", "e8": "E8", "outdoor_e8": "OUTDOOR_E8"}
E8_MAX_BYTES = 6


# Named monitor scales (HM 0x1A): MonitorScale value and the factor other
# formats apply. A number is a plain factor, as before.
MONITOR_SCALES = {
    "raw": (1, 1.0),
    "temperature": (2, 1.0),
    "div10": (3, 0.1),
    "mul10": (4, 10.0),
    "mul100": (5, 100.0),
}


def monitor_scale(value):
    if isinstance(value, str) and value.strip().lower() in MONITOR_SCALES:
        return value.strip().lower()
    return cv.float_(value)


def _validate_sensor_source(item):
    source = item[CONF_SOURCE]
    if source == "monitor":
        for key in (CONF_FIRST_BYTE, CONF_BYTE_COUNT):
            if key in item:
                raise cv.Invalid(f"{key} needs source: e8 or outdoor_e8; a monitor code is always one value", path=[key])
        return item
    if item[CONF_ADDRESS] == 0xFF:
        raise cv.Invalid(
            f"address 0xFF can't be read with source: {source}: it is a command in the monitor codes, and nobody has "
            "tried it here", path=[CONF_ADDRESS])
    if item.get(CONF_SCALE) == "temperature":
        if item.setdefault(CONF_BYTE_COUNT, 1) != 1:
            raise cv.Invalid(f"scale: temperature reads one byte of an E8 answer; {CONF_BYTE_COUNT} must be 1",
                             path=[CONF_BYTE_COUNT])
    if item.get(CONF_FIRST_BYTE, 0) + item.get(CONF_BYTE_COUNT, 0) > E8_MAX_BYTES:
        raise cv.Invalid(f"{CONF_FIRST_BYTE} + {CONF_BYTE_COUNT} must not exceed {E8_MAX_BYTES}, the longest E8 answer",
                         path=[CONF_BYTE_COUNT])
    return item


SENSOR_ITEM_SCHEMA = cv.All(cv.Schema({
    # monitor: service monitor code. e8, outdoor_e8: E8 number of the indoor or outdoor unit (Normal/HM).
    cv.Optional(CONF_SOURCE, default="monitor"): cv.one_of(*READ_SOURCES, lower=True),
    cv.Required(CONF_ADDRESS): cv.uint8_t,                           # sensor ID to query via 0x17
    # Which bytes of an E8 answer; default all of it, up to 4 bytes.
    cv.Optional(CONF_FIRST_BYTE): cv.int_range(min=0, max=5),
    cv.Optional(CONF_BYTE_COUNT): cv.int_range(min=1, max=4),
    # raw | temperature | div10 | mul10 | mul100, or a factor. Omitted: by code on HM, 1.0 elsewhere.
    cv.Optional(CONF_SCALE): monitor_scale,
    cv.Optional(CONF_INTERVAL, default="5min"): cv.positive_time_period_milliseconds,
    # Optional plausibility range in published units; values outside are not published.
    cv.Optional(CONF_VALID_RANGE): _valid_range(),
    cv.Required("sensor"): sensor.sensor_schema(),                   # standard sensor schema (name, unit_of_measurement, etc.)
}), _validate_sensor_source)

ReadSource = toshiba_ab_ns.enum("ReadSource", is_class=True)

ToshibaAbClimate =  toshiba_ab_ns.class_(
    "ToshibaAbClimate", climate.Climate, uart.UARTDevice, cg.Component
)
ToshibaAbEstiaZoneClimate = toshiba_ab_ns.class_(
    "ToshibaAbEstiaZoneClimate", climate.Climate
)
ToshibaAbEstiaCurveShiftSelect = toshiba_ab_ns.class_(
    "ToshibaAbEstiaCurveShiftSelect", select.Select
)
ToshibaAbVentSwitch =  toshiba_ab_ns.class_(
    "ToshibaAbVentSwitch", switch.Switch, cg.Component
)

ToshibaAbMonitorScanButton = toshiba_ab_ns.class_("ToshibaAbMonitorScanButton", button.Button)
ToshibaAbE8ScanButton = toshiba_ab_ns.class_("ToshibaAbE8ScanButton", button.Button)
ToshibaAbSnapshotButton = toshiba_ab_ns.class_("ToshibaAbSnapshotButton", button.Button)
ToshibaAbReadSwitch = toshiba_ab_ns.class_("ToshibaAbReadSwitch", switch.Switch, cg.Component)
ToshibaAbRestorePowerSwitch = toshiba_ab_ns.class_(
    "ToshibaAbRestorePowerSwitch", switch.Switch, cg.Component
)
ToshibaAbFunctionSwitch = toshiba_ab_ns.class_(
    "ToshibaAbFunctionSwitch", switch.Switch, cg.Component
)
ToshibaAbReadOnlySwitch = toshiba_ab_ns.class_(
    "ToshibaAbReadOnlySwitch", switch.Switch, cg.Component
)
ToshibaAbEstiaZone1Switch = toshiba_ab_ns.class_(
    "ToshibaAbEstiaZone1Switch", switch.Switch, cg.Component
)
ToshibaAbEstiaDhwBoostSwitch = toshiba_ab_ns.class_(
    "ToshibaAbEstiaDhwBoostSwitch", switch.Switch, cg.Component
)
ToshibaAbEstiaAntibacteriaSwitch = toshiba_ab_ns.class_(
    "ToshibaAbEstiaAntibacteriaSwitch", switch.Switch, cg.Component
)

ToshibaAbEstiaFrostProtectionSwitch = toshiba_ab_ns.class_(
    "ToshibaAbEstiaFrostProtectionSwitch", switch.Switch, cg.Component
)

ToshibaAbEstiaNightSetbackSwitch = toshiba_ab_ns.class_(
    "ToshibaAbEstiaNightSetbackSwitch", switch.Switch, cg.Component
)

ToshibaAbEstiaSilentModeSwitch = toshiba_ab_ns.class_(
    "ToshibaAbEstiaSilentModeSwitch", switch.Switch, cg.Component
)

ToshibaAbOnDataReceivedTrigger = toshiba_ab_ns.class_(
    "ToshibaAbOnDataReceivedTrigger", automation.Trigger.template()
)

ToshibaAbSendRawFrameAction = toshiba_ab_ns.class_(
    "ToshibaAbSendRawFrameAction", automation.Action
)

# ESPHome added the ``synchronous`` registration flag after the 2025.11
# release. Pass it when supported, while remaining loadable by older versions.
RAW_FRAME_ACTION_OPTIONS = (
    {"synchronous": True}
    if "synchronous" in inspect.signature(automation.register_action).parameters
    else {}
)

ToshibaAbWallMountedLouvreSelect = toshiba_ab_ns.class_(
    "ToshibaAbWallMountedLouvreSelect", select.Select
)

FrameFormat = toshiba_ab_ns.enum("FrameFormat")
FRAME_FORMATS = {
    "auto": None,
    "n": FrameFormat.NORMAL,
    "normal": FrameFormat.NORMAL,
    "u": FrameFormat.TU2C,
    "wrapped": FrameFormat.TU2C,
    "tu2c": FrameFormat.TU2C,
    "tcc-link": FrameFormat.NORMAL,
    "a0": FrameFormat.A0,
    "estia_a0": FrameFormat.A0,
    "hm": FrameFormat.HM,
    "estia": FrameFormat.ESTIA,
}


CONF_REPORT_SENSOR_TEMP = "report_sensor_temp" # Report external temperature (from any ESPHome sensor) to the AC
CONF_FILTER_ALERT = "filter_alert" #report filter alert status as binary sensor
CONF_MODE_CONFLICT = "mode_conflict"
CONF_PREHEATING = "preheating"
CONF_LOUVER_SWING = "louver_swing"
CONF_LOUVER_POSITION = "louver_position"
CONF_FAN_STEP = "fan_step"
CONF_REMOTE_SENSOR_TEMPERATURE = "remote_sensor_temperature"

def _normalize_report_sensor_temp(config):
    # Accept the legacy alias; the explicit new name takes precedence.
    config["enforce_use"] = config.get("enforce_use", config.get("enabled", False))
    config.pop("enabled", None)
    return config


REPORT_SENSOR_TEMP_SCHEMA = cv.All(cv.Schema({
    cv.Optional("enforce_use"): cv.boolean,
    cv.Optional("enabled"): cv.boolean,
    cv.Required(CONF_SENSOR): cv.use_id(sensor.Sensor),
    cv.Optional(CONF_INTERVAL, default="5min"): cv.positive_time_period_milliseconds,
}), _normalize_report_sensor_temp)


CONF_HARDWARE_UART_RX_PIN = "hardware_uart_rx_pin"
CONF_HARDWARE_UART_PARITY = "hardware_uart_parity"
# Internal metadata from final validation; no additional YAML setting.
CONF_INTERRUPTIBLE_TX = "_interruptible_tx"
CONF_PARITY = "parity"

HARDWARE_UART_PARITY = {
    "NONE": 0,
    "EVEN": 1,
    "ODD": 2,
}


def _hardware_uart_rx_pin(value):
    """Accept GPIO3 or GPIO13 — the only ESP8266 UART0 hardware RX pins.

    Lets an ESP8266 install whose RX is on a hardware-UART pin (but whose TX is
    not, so ESPHome would otherwise bit-bang both) move RX onto the real hardware
    UART. This removes the software-serial RX busy-wait that starves Wi-Fi and
    trips the watchdog on busy buses. TX stays on the configured uart tx_pin.
    """
    original = value
    if isinstance(value, str) and value.strip().upper().startswith("GPIO"):
        value = value.strip()[4:]
    try:
        num = int(value)
    except (TypeError, ValueError):
        raise cv.Invalid(
            f"{CONF_HARDWARE_UART_RX_PIN} must be GPIO3 or GPIO13, got {original!r}"
        )
    if num not in (3, 13):
        raise cv.Invalid(
            f"{CONF_HARDWARE_UART_RX_PIN} must be GPIO3 or GPIO13 "
            "(the only ESP8266 hardware UART0 RX pins)"
        )
    return num


def _add_automatic_entities(config):
    if str(config.get(CONF_FRAME_FORMAT, "auto")).lower() == "a0":
        config.setdefault(CONF_ZONE1_CLIMATE, True)
    if str(config.get(CONF_FRAME_FORMAT, "auto")).lower() == "estia":
        config.setdefault(CONF_FAULT_CODE, {CONF_NAME: "Toshiba Fault Code"})
        config.setdefault(CONF_FAULT_ACTIVE, {CONF_NAME: "Toshiba Fault Active"})
    return config


def _water_thermostat(default_name, default_max=65):
    schema = climate.climate_schema(ToshibaAbEstiaZoneClimate).extend({
        cv.Optional("supports_heat", default=True): cv.boolean,
        cv.Optional("supports_cool", default=True): cv.boolean,
        cv.Optional("supports_auto", default=True): cv.boolean,
    })

    def validate(value):
        if value is False:
            return False
        if value is True:
            value = {CONF_NAME: default_name}
        elif isinstance(value, dict):
            value = dict(value)
            value.setdefault(CONF_NAME, default_name)
        value = schema(value)
        visual = value.setdefault("visual", {})
        visual.setdefault("min_temperature", 20)
        visual.setdefault("max_temperature", default_max)
        visual.setdefault("temperature_step", {"target_temperature": 0.5, "current_temperature": 0.5})
        return value

    return validate


def _validate_hm_transmit_framing(config):
    if config[CONF_HM_TRANSMIT_FRAMING] == "hm" and config[CONF_FRAME_FORMAT] != "hm":
        raise cv.Invalid(
            "hm_transmit_framing: hm requires frame_format: hm "
            f"(frame_format is {config[CONF_FRAME_FORMAT]})"
        )
    return config


def _validate_fan_levels(config):
    tu2c = config[CONF_FRAME_FORMAT] in ("tu2c", "u", "wrapped")
    config.setdefault(CONF_FAN_LEVELS, 5 if tu2c else 3)
    if config[CONF_FAN_LEVELS] == 5 and not tu2c:
        raise cv.Invalid("fan_levels: 5 requires frame_format: tu2c")
    return config


def _validate_wall_mounted_louvre(config):
    if CONF_WALL_MOUNTED_LOUVRE in config and config[CONF_FRAME_FORMAT] not in (
        "auto", "n", "normal", "tcc-link"
    ):
        raise cv.Invalid("wall_mounted_louvre requires classic TCC-Link (auto or normal frame_format)")
    if config.get(CONF_ZONE2_CLIMATE) and config[CONF_FRAME_FORMAT] != "a0":
        raise cv.Invalid("zone2_climate requires frame_format: a0")
    if CONF_CURVE_SHIFT in config and config[CONF_FRAME_FORMAT] != "estia":
        raise cv.Invalid("curve_shift requires frame_format: estia (first-generation R410A)")
    if config[CONF_FRAME_FORMAT] == "hm":
        for item in config.get(CONF_SENSORS, []):
            if item[CONF_ADDRESS] == 0xFF and item[CONF_SOURCE] == "monitor":
                raise cv.Invalid(
                    "sensors: address 0xFF can't be polled: on a u-series VRF monitor code 0xFF is a command that "
                    "clears the outdoor unit's check code (the error is cleared and the display counts down)"
                )
    for key in (CONF_WATCH, CONF_SNAPSHOT):
        if key in config and config[CONF_FRAME_FORMAT] not in ("auto", "n", "normal", "tcc-link", "hm"):
            raise cv.Invalid(f"{key} requires a Normal or HM bus (frame_format: auto, normal or hm)")
    for item in config.get(CONF_SENSORS, []):
        if item[CONF_SOURCE] != "monitor" and config[CONF_FRAME_FORMAT] not in ("auto", "n", "normal", "tcc-link", "hm"):
            raise cv.Invalid(
                f"sensors: source: {item[CONF_SOURCE]} requires a Normal or HM bus (frame_format: auto, normal or hm)")
    for mode, lo, hi in (("cool", CONF_COOL_MIN, CONF_COOL_MAX), ("heat", CONF_HEAT_MIN, CONF_HEAT_MAX)):
        if lo in config and hi in config and config[lo] > config[hi]:
            raise cv.Invalid(f"{lo} must not exceed {hi}")
    if config.get(CONF_ENFORCE_LIMITS) and not any(key in config for key in LIMIT_KEYS):
        raise cv.Invalid(f"{CONF_ENFORCE_LIMITS} needs at least one of {', '.join(LIMIT_KEYS)}")
    if any(key in config for key in LIMIT_KEYS):
        if config[CONF_FRAME_FORMAT] in ("a0", "estia_a0", "estia"):
            _LOGGER.warning("Setpoint limits have no effect with frame_format: %s", config[CONF_FRAME_FORMAT])
        visual = config.get("visual", {})
        vmin, vmax = visual.get("min_temperature", 10.0), visual.get("max_temperature", 30.0)
        for key in LIMIT_KEYS:
            if key in config and not vmin <= config[key] <= vmax:
                _LOGGER.warning(
                    "%s (%.1f °C) is outside visual min_temperature/max_temperature (%.1f to %.1f °C): "
                    "Home Assistant can't reach it", key, config[key], vmin, vmax)
    if CONF_FUNCTIONS in config and config[CONF_FRAME_FORMAT] not in ("auto", "n", "normal", "tcc-link", "hm"):
        raise cv.Invalid("functions requires a Normal or HM bus (frame_format: auto, normal or hm)")
    if CONF_SILENT_MODE in config and config[CONF_FRAME_FORMAT] != "estia":
        raise cv.Invalid("silent_mode requires frame_format: estia (first-generation R410A)")
    if (CONF_FAULT_CODE in config or CONF_FAULT_ACTIVE in config) and config[CONF_FRAME_FORMAT] not in ("estia", "hm"):
        raise cv.Invalid("fault_code and fault_active require frame_format: estia (first-generation R410A) or hm")
    return config


# The bus quiet before a scan's or snapshot's own question. The wired remote
# waits up to 180 ms before it talks: not near that.
_QUIET_TIME = cv.All(
    cv.positive_time_period_milliseconds,
    cv.Range(min=cv.TimePeriod(milliseconds=250), max=cv.TimePeriod(milliseconds=500)))


def _monitor_scan_schema(value):
    value = cv.Schema(
        {
            cv.Required(CONF_BUTTON): cv.maybe_simple_value(
                button.button_schema(ToshibaAbMonitorScanButton, entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
                key=CONF_NAME,
            ),
            cv.Optional(CONF_STOP_BUTTON): cv.maybe_simple_value(
                button.button_schema(ToshibaAbMonitorScanButton, entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
                key=CONF_NAME,
            ),
            # Every indoor or outdoor E8 number, 0x00 to 0xFE.
            **{
                cv.Optional(key): cv.maybe_simple_value(
                    button.button_schema(ToshibaAbE8ScanButton, entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
                    key=CONF_NAME,
                )
                for key in E8_SCAN_BUTTONS
            },
            cv.Optional(CONF_PROGRESS): cv.maybe_simple_value(
                text_sensor.text_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
                key=CONF_NAME,
            ),
            # How long to wait for a reply to one query.
            cv.Optional(CONF_REPLY_TIMEOUT, default="5s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(seconds=60)),
            ),
            # Minimum gap between queries; never below the regular monitor spacing.
            cv.Optional(CONF_SPACING, default="1s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(seconds=60)),
            ),
            # The snapshot's sending rule instead of spacing: this much quiet since the last
            # byte, plus a random 0 to 50 ms.
            cv.Optional(CONF_QUIET_TIME): _QUIET_TIME,
            # After this long, normal polling runs for a minute, then the scan carries on.
            cv.Optional(CONF_MAX_PAUSE): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=60), max=cv.TimePeriod(seconds=120)),
            ),
            # Builds the memory scan, started from a lambda: start_memory_scan(outdoor, first, last).
            cv.Optional(CONF_MEMORY_SCAN, default=False): cv.boolean,
            cv.Optional(CONF_FIRST_CODE, default=0x00): cv.hex_uint8_t,
            # 0xFF clears the outdoor unit's check code: skipped even if asked for.
            cv.Optional(CONF_LAST_CODE, default=0xFE): cv.hex_uint8_t,
        }
    )(value)
    if value[CONF_FIRST_CODE] > value[CONF_LAST_CODE]:
        raise cv.Invalid("first_code must not exceed last_code")
    return value


def _read_list(value):
    """Numbers of one read source: no repeats, and never 0xFF."""
    numbers = cv.ensure_list(cv.hex_uint8_t)(value)
    for i, number in enumerate(numbers):
        if number == 0xFF:
            raise cv.Invalid("0xFF can't be read: as a monitor code it is a command that clears the outdoor unit's "
                             "fault code, and it is refused for E8 numbers too", path=[i])
        if number in numbers[:i]:
            raise cv.Invalid(f"0x{number:02X} is listed twice", path=[i])
    return numbers


READ_LISTS = {cv.Optional(key, default=[]): _read_list for key in READ_SOURCES}


def _some_read_list(value):
    if not any(value[key] for key in READ_SOURCES):
        raise cv.Invalid(f"at least one of {', '.join(READ_SOURCES)} must list a number")
    return value


WATCH_SCHEMA = cv.All(cv.Schema({
    cv.Required(CONF_SWITCH): cv.maybe_simple_value(
        switch.switch_schema(ToshibaAbReadSwitch, default_restore_mode="RESTORE_DEFAULT_OFF",
                             entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
        key=CONF_NAME,
    ),
    cv.Optional(CONF_INTERVAL, default="60s"): cv.All(
        cv.positive_time_period_milliseconds, cv.Range(min=cv.TimePeriod(seconds=10))),
    **READ_LISTS,
}), _some_read_list)


def _has_trigger(value):
    if CONF_BUTTON not in value and CONF_SWITCH not in value:
        raise cv.Invalid(f"a {CONF_BUTTON} or a {CONF_SWITCH} is needed to start it")
    return value


SNAPSHOT_SCHEMA = cv.All(cv.Schema({
    cv.Optional(CONF_BUTTON): cv.maybe_simple_value(
        button.button_schema(ToshibaAbSnapshotButton, entity_category=ENTITY_CATEGORY_DIAGNOSTIC), key=CONF_NAME),
    cv.Optional(CONF_SWITCH): cv.maybe_simple_value(
        switch.switch_schema(ToshibaAbReadSwitch, default_restore_mode="RESTORE_DEFAULT_OFF",
                             entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
        key=CONF_NAME,
    ),
    cv.Optional(CONF_INTERVAL, default="60min"): cv.All(
        cv.positive_time_period_milliseconds, cv.Range(min=cv.TimePeriod(minutes=60), max=cv.TimePeriod(hours=24))),
    cv.Optional(CONF_QUIET_TIME, default="500ms"): _QUIET_TIME,
    **READ_LISTS,
}), _has_trigger, _some_read_list)


def _function_switch(extra=None):
    # No restore: a restored "on" would be written to the unit at boot.
    schema = switch.switch_schema(ToshibaAbFunctionSwitch, default_restore_mode="DISABLED")
    if extra:
        schema = schema.extend(extra)
    return cv.maybe_simple_value(schema, key=CONF_NAME)


FUNCTIONS_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_NIGHT_OPERATION): _function_switch(
            {cv.Optional(CONF_RESEND_INTERVAL): cv.positive_time_period_milliseconds}
        ),
        cv.Optional(CONF_ENERGY_SAVING): _function_switch(),
        cv.Optional(CONF_SOFT_COOLING): _function_switch(),
        # Read-only: the percentage is set on the wired remote (it restarts the system).
        cv.Optional(CONF_ENERGY_SAVING_PERCENT): sensor.sensor_schema(
            unit_of_measurement="%",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
)


CONFIG_SCHEMA = cv.All(
    cv.rename_key(CONF_HOTWATER_PUMP_HEATING, CONF_DHW_COMPRESSOR_ACTIVE),
    cv.rename_key(CONF_HOTWATER_RESISTOR_HEATING, CONF_DHW_RESISTOR_ACTIVE),
    _add_automatic_entities,
    climate._CLIMATE_SCHEMA.extend(
    {
        cv.Optional(CONF_WALL_MOUNTED_LOUVRE): select.select_schema(ToshibaAbWallMountedLouvreSelect),
        cv.Optional(CONF_CURVE_SHIFT): select.select_schema(
            ToshibaAbEstiaCurveShiftSelect,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:chart-bell-curve-cumulative",
        ),
        cv.Optional(CONF_MASTER): cv.uint8_t,
        cv.Optional(CONF_REMOTE): cv.uint8_t,
        cv.Optional(CONF_COMMAND_MODE_READ, default=0x08): cv.uint8_t,
        cv.Optional(CONF_COMMAND_MODE_WRITE, default=0x80): cv.uint8_t,
        cv.Optional(CONF_FRAME_FORMAT, default="auto"): cv.one_of(*FRAME_FORMATS, lower=True),
        cv.Optional(CONF_HM_TRANSMIT_FRAMING, default="classic"): cv.one_of("classic", "hm", lower=True),
        cv.Optional(CONF_FILTER_FRAMES, default=True): cv.boolean,
        cv.Optional(CONF_FAN_LEVELS): cv.one_of(3, 5, int=True),
        cv.Optional(CONF_PACKET_MIN_WAIT, default="200ms"): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_AUTORESET_ERRORS, default=False): cv.boolean,
        # Manual override for hardware UART0 RX. The common ESP8266 case
        # (uart.rx_pin GPIO13 with a non-UART0 TX pin) is auto-detected below.
        cv.Optional(CONF_HARDWARE_UART_RX_PIN): _hardware_uart_rx_pin,

        cv.GenerateID(): cv.declare_id(ToshibaAbClimate),
        cv.Optional(CONF_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class = DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_FAULT_CODE): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_FAULT_ACTIVE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_VENT): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                cv.Schema(
                    {
                        cv.GenerateID(): cv.declare_id(ToshibaAbVentSwitch),
                    }
                )
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_READ_ONLY_SWITCH): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                cv.Schema(
                    {
                        cv.GenerateID(): cv.declare_id(ToshibaAbReadOnlySwitch),
                    }
                )
            ),
            key=CONF_NAME,
        ),

        cv.Optional(CONF_ZONE1_SWITCH): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                cv.Schema(
                    {
                        cv.GenerateID(): cv.declare_id(ToshibaAbEstiaZone1Switch),
                    }
                )
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_DHW_BOOST): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                cv.Schema(
                    {
                        cv.GenerateID(): cv.declare_id(ToshibaAbEstiaDhwBoostSwitch),
                    }
                )
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_ANTIBACTERIA): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                cv.Schema(
                    {
                        cv.GenerateID(): cv.declare_id(ToshibaAbEstiaAntibacteriaSwitch),
                    }
                )
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_FROST_PROTECTION): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                {cv.GenerateID(): cv.declare_id(ToshibaAbEstiaFrostProtectionSwitch)}
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_NIGHT_SETBACK): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                {cv.GenerateID(): cv.declare_id(ToshibaAbEstiaNightSetbackSwitch)}
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_SILENT_MODE): cv.maybe_simple_value(
            switch._SWITCH_SCHEMA.extend(
                {cv.GenerateID(): cv.declare_id(ToshibaAbEstiaSilentModeSwitch)}
            ),
            key=CONF_NAME,
        ),
        cv.Optional(CONF_ZONE1_WATER_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_ZONE1_TARGET_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_DHW_CURRENT_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_COMPRESSOR_DISCHARGE_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_CONDENSER_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WATER_INLET_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WATER_OUTLET_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WATER_HEATER_OUTLET_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_ZONE2_WATER_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_SUCTION_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement="°C", accuracy_decimals=1,
            device_class="temperature",
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_OUTDOOR_COIL_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement="°C", accuracy_decimals=1,
            device_class="temperature",
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_OUTDOOR_PIPE_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement="°C", accuracy_decimals=1,
            device_class="temperature",
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_LOW_PRESSURE): sensor.sensor_schema(
            unit_of_measurement="MPa", accuracy_decimals=2,
            device_class="pressure",
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WATER_FLOW): sensor.sensor_schema(
            unit_of_measurement="L/min", accuracy_decimals=1,
            device_class="volume_flow_rate",
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_COMPRESSOR_FREQUENCY): sensor.sensor_schema(
            unit_of_measurement="Hz", accuracy_decimals=0,
            device_class="frequency",
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_FAN_SPEED): sensor.sensor_schema(
            unit_of_measurement="rpm", accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_MIXING_VALVE_POSITION): sensor.sensor_schema(
            unit_of_measurement="steps", accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WATERPUMP_DUTY): sensor.sensor_schema(
            unit_of_measurement="%", accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_DHW_COMPRESSOR_HOURS): sensor.sensor_schema(
            unit_of_measurement="h", accuracy_decimals=0,
            device_class="duration",
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_ZONE2_CLIMATE, default=False): _water_thermostat("Toshiba Estia Zone 2 Water", 40),
        cv.Optional(CONF_ZONE1_CLIMATE): _water_thermostat("Toshiba Estia Zone 1 Water"),
        cv.Optional(CONF_DHW_COMPRESSOR_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_DHW_RESISTOR_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_WATERPUMP_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_HEATING_COOLING_COMPRESSOR_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_HEATING_RESISTOR_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_HEATING_EXTERNAL_BOOSTER_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_TEST_MODE_ACTIVE): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_REMOTE_ERROR): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_FAILED_CRCS): sensor.sensor_schema(
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # Reader health entities are created for every component instance so
        # users do not need to opt in from YAML.
        cv.Optional(CONF_NOISE_RATE, default={"name": "Toshiba Noise Rate"}): sensor.sensor_schema(
            unit_of_measurement="errors/min",
            accuracy_decimals=2,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        **{
            cv.Optional(key): sensor.sensor_schema(
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            )
            for key in (CONF_RX_ERROR_EVENTS, CONF_RX_ERROR_EVENTS_TX, CONF_TX_ECHO_MISMATCHES)
        },
        cv.Optional(CONF_CRC_FAILURES_5MIN, default={"name": "Toshiba CRC Failures (5 min)"}): sensor.sensor_schema(
            unit_of_measurement="failures/5min",
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_INDOOR_UNIT_COUNT, default={"name": "Toshiba Indoor Unit Count"}): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_INDOOR_UNITS, default={"name": "Toshiba Indoor Units"}): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_REMOTE_COUNT, default={"name": "Toshiba Remote Count"}): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_REMOTE_ADDRESSES, default={"name": "Toshiba Remote Addresses"}): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_ON_DATA_RECEIVED): automation.validate_automation(
            {
               cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(ToshibaAbOnDataReceivedTrigger),
            }
        ),
        cv.Optional(CONF_AUTONOMOUS, default=True): cv.boolean,
        cv.Optional(CONF_ALWAYS_REPORT_TEMPERATURE, default=False): cv.boolean,
        cv.Optional(CONF_INTAKE_AIR_TEMPERATURE, default={CONF_NAME: "Intake Air Temperature"}): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # HM 0x1A monitor temperatures: whole °F on UL models, whole °C on others;
        # legacy (default) keeps the original raw / 2 - 15 °C decode.
        cv.Optional(CONF_MONITOR_TEMPERATURE_UNIT, default="legacy"): cv.one_of(
            *MONITOR_UNITS, lower=True
        ),
        # Default scales of HM monitor codes: none (TA and TCJ as temperatures,
        # the rest raw x scale) or the u-series VRF service manual's table.
        cv.Optional(CONF_MONITOR_CODE_TABLE, default="none"): cv.one_of("none", "vrf_u_series", lower=True),
        # On while a wired remote's field-setting session runs or settles (Normal/HM). This, a power restore
        # option or a hint turns the session guard on; without them it is off.
        cv.Optional(CONF_SETTING_MODE): binary_sensor.binary_sensor_schema(),
        # One-shot scan of monitor codes 0x00-0xFF, one log line per code (Normal/HM only).
        cv.Optional(CONF_MONITOR_SCAN): _monitor_scan_schema,
        # Numbers asked while a switch is on, answered only in the log (Normal/HM).
        cv.Optional(CONF_WATCH): WATCH_SCHEMA,
        # Listed numbers read in one go, on a button or every hour (Normal/HM).
        cv.Optional(CONF_SNAPSHOT): SNAPSHOT_SCHEMA,
        # Range of the TA and external sensor values the regular temperature report may send, °C (Normal/HM).
        cv.Optional(CONF_INTAKE_AIR_VALID_RANGE, default={}): _valid_range(0.0, 45.0),
        cv.Optional(CONF_SETTING_MODE_SETTLE_TIME, default="60s"): cv.positive_time_period_milliseconds,
        # Turn the unit back on after a setting session if it was on before (Normal/HM).
        cv.Optional(CONF_RESTORE_POWER_AFTER_SETTING_MODE, default=False): cv.boolean,
        cv.Optional(CONF_RESTORE_POWER_SWITCH): cv.maybe_simple_value(
            switch.switch_schema(ToshibaAbRestorePowerSwitch, default_restore_mode="RESTORE_DEFAULT_ON"),
            key=CONF_NAME,
        ),
        # Wall-head bus without a hint: an off this recent before the exit marker counts as "on before".
        cv.Optional(CONF_UNCOMMANDED_OFF_WINDOW, default="20min"): cv.positive_time_period_milliseconds,
        # Another board's setting_mode, mirrored (e.g. packet_transport), and its provider status.
        cv.Optional(CONF_SETTING_MODE_HINT): cv.use_id(binary_sensor.BinarySensor),
        cv.Optional(CONF_SETTING_MODE_HINT_STATUS): cv.use_id(binary_sensor.BinarySensor),
        cv.Optional(CONF_FUNCTIONS): FUNCTIONS_SCHEMA,
        # Per-mode setpoint limits for commands (cool also applies to dry; auto uses the wider range).
        cv.Optional(CONF_COOL_MIN): cv.temperature,
        cv.Optional(CONF_COOL_MAX): cv.temperature,
        cv.Optional(CONF_HEAT_MIN): cv.temperature,
        cv.Optional(CONF_HEAT_MAX): cv.temperature,
        cv.Optional(CONF_ENFORCE_LIMITS, default=False): cv.boolean,
        cv.Optional(CONF_READ_ONLY, default=False): cv.boolean,
        cv.Optional(CONF_PING, default=True): cv.boolean,
        cv.Optional(CONF_SENSORS, default=[]): cv.ensure_list(SENSOR_ITEM_SCHEMA),
        cv.Optional(CONF_REPORT_SENSOR_TEMP): REPORT_SENSOR_TEMP_SCHEMA,
        cv.Optional(CONF_FILTER_ALERT): binary_sensor.binary_sensor_schema(),
        # Read-only status extras (0x1C/0x58 flags byte).
        cv.Optional(CONF_MODE_CONFLICT): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_PREHEATING): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_LOUVER_SWING): binary_sensor.binary_sensor_schema(),
        cv.Optional(CONF_LOUVER_POSITION): sensor.sensor_schema(accuracy_decimals=0),
        cv.Optional(CONF_FAN_STEP): sensor.sensor_schema(accuracy_decimals=0),
        cv.Optional(CONF_REMOTE_SENSOR_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        # Estia sensors
        cv.Optional(CONF_OUTDOOR_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_DHW_SETPOINT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_ZONE1_SETPOINT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_ZONE2_SETPOINT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMP1): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMP2): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMP3): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMP4): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMP5): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMP6): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_COMPRESSOR_HOURS): sensor.sensor_schema(
            unit_of_measurement=UNIT_HOUR,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_WATERPUMP_HOURS): sensor.sensor_schema(
            unit_of_measurement=UNIT_HOUR,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_BACKUP_HEATER_HOURS): sensor.sensor_schema(
            unit_of_measurement=UNIT_HOUR,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_DEMAND_ENABLED, default=False): cv.boolean,
        cv.Optional(CONF_DEMAND): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
    ).extend(uart.UART_DEVICE_SCHEMA).extend(cv.COMPONENT_SCHEMA),
    _validate_wall_mounted_louvre,
    _validate_fan_levels,
    _validate_hm_transmit_framing,
)


def _pin_number(config):
    if not isinstance(config, dict):
        return None
    return config.get(CONF_NUMBER)


def _uart_hub_config(config, callback):
    cv.Schema(
        {cv.Required(CONF_UART_ID): fv.id_declaration_match_schema(callback)},
        extra=cv.ALLOW_EXTRA,
    )(config)


def _auto_hardware_uart_rx_pin(config):
    # On ESP8266, a bus wired as TX=software pin + RX=GPIO13 makes ESPHome use
    # software serial for both directions. Remove RX from the ESPHome UART hub so
    # it stays TX-only, then let this component read GPIO13 through UART0 swap.
    # For every other RX pin, leave the hub untouched and keep the normal ESPHome
    # UART receive path unless hardware_uart_rx_pin is set explicitly. If TX is
    # GPIO15, ESPHome can already use swapped UART0 by itself.
    if not CORE.is_esp8266 or CONF_HARDWARE_UART_RX_PIN in config:
        return None

    auto_pin = None

    def detect_hub(hub_config):
        nonlocal auto_pin
        rx_num = _pin_number(hub_config.get(CONF_RX_PIN))
        tx_num = _pin_number(hub_config.get(CONF_TX_PIN))
        if rx_num == 13 and tx_num != 15:
            auto_pin = rx_num
            hub_config.pop(CONF_RX_PIN, None)
        return hub_config

    _uart_hub_config(config, detect_hub)
    return auto_pin


def _hardware_uart_parity(config):
    parity = None

    def detect_hub(hub_config):
        nonlocal parity
        parity = hub_config.get(CONF_PARITY, "NONE")
        return hub_config

    _uart_hub_config(config, detect_hub)
    return HARDWARE_UART_PARITY[str(parity).upper()]


def validate_uart(config):
    # When hardware_uart_rx_pin is set explicitly, or when we can auto-detect the
    # ESP8266 GPIO13 RX/software-TX case, the component owns RX via UART0 and the
    # ESPHome `uart:` hub must be TX-only. Otherwise keep requiring uart.rx_pin.
    auto_rx_pin = _auto_hardware_uart_rx_pin(config)
    require_rx = CONF_HARDWARE_UART_RX_PIN not in config and auto_rx_pin is None
    uart.final_validate_device_schema(
        "tcc_link", baud_rate=2400, require_rx=require_rx, require_tx=False
    )(config)
    if auto_rx_pin is not None:
        config[CONF_HARDWARE_UART_RX_PIN] = auto_rx_pin
    if CONF_HARDWARE_UART_RX_PIN in config:
        config[CONF_HARDWARE_UART_PARITY] = _hardware_uart_parity(config)
        if CORE.is_esp8266:
            def detect_software_tx(hub):
                tx = hub.get(CONF_TX_PIN)
                # Keep hardware-capable TX pins on the parent driver. Also
                # retain legacy flash-pin configurations (e.g. v3 GPIO10),
                # which EspSoftwareSerial rejects on a regular ESP8266.
                if _pin_number(tx) in (0, 3, 4, 5, 12, 13, 14, 16):
                    config[CONF_INTERRUPTIBLE_TX] = {
                        "pin": tx,
                        "parity": str(hub.get(CONF_PARITY, "NONE")).upper(),
                        "data_bits": hub.get("data_bits", 8),
                        "stop_bits": hub.get("stop_bits", 1),
                    }
                return hub
            _uart_hub_config(config, detect_software_tx)
    for key in (CONF_RX_ERROR_EVENTS, CONF_RX_ERROR_EVENTS_TX):
        if key in config and not (CORE.is_esp8266 and CONF_HARDWARE_UART_RX_PIN in config):
            raise cv.Invalid(f"{key} needs ESP8266 hardware UART0 receive (RX on GPIO13 or hardware_uart_rx_pin)")
    return config


FINAL_VALIDATE_SCHEMA = validate_uart


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])

    await cg.register_component(var, config)
    await climate.register_climate(var, config)
    await uart.register_uart_device(var, config)

    if config.get(CONF_ZONE2_CLIMATE):
        zone2 = cg.new_Pvariable(config[CONF_ZONE2_CLIMATE][CONF_ID], var, 2)
        await climate.register_climate(zone2, config[CONF_ZONE2_CLIMATE])
        cg.add(zone2.set_supports_heat(config[CONF_ZONE2_CLIMATE]["supports_heat"]))
        cg.add(zone2.set_supports_cool(config[CONF_ZONE2_CLIMATE]["supports_cool"]))
        cg.add(zone2.set_supports_auto(config[CONF_ZONE2_CLIMATE]["supports_auto"]))
        cg.add(var.set_zone2_climate(zone2))

    if config.get(CONF_ZONE1_CLIMATE):
        zone1_climate = cg.new_Pvariable(config[CONF_ZONE1_CLIMATE][CONF_ID], var)
        await climate.register_climate(zone1_climate, config[CONF_ZONE1_CLIMATE])
        cg.add(zone1_climate.set_supports_heat(config[CONF_ZONE1_CLIMATE]["supports_heat"]))
        cg.add(zone1_climate.set_supports_cool(config[CONF_ZONE1_CLIMATE]["supports_cool"]))
        cg.add(zone1_climate.set_supports_auto(config[CONF_ZONE1_CLIMATE]["supports_auto"]))
        cg.add(var.set_zone1_climate(zone1_climate))

    if CONF_WALL_MOUNTED_LOUVRE in config:
        louvre = await select.new_select(
            config[CONF_WALL_MOUNTED_LOUVRE], var, options=["Swing", "Top", "Middle", "Bottom", "Lowest"]
        )
        cg.add(var.set_wall_mounted_louvre_select(louvre))

    if CONF_MASTER in config:
        cg.add(var.set_master_address(config[CONF_MASTER]))
    if CONF_REMOTE in config:
        cg.add(var.set_remote_address(config[CONF_REMOTE]))

    if CONF_CURVE_SHIFT in config:
        curve_shift = await select.new_select(
            config[CONF_CURVE_SHIFT], var, options=[str(i) for i in range(-5, 6)]
        )
        cg.add(var.set_curve_shift_select(curve_shift))

    if CONF_COMMAND_MODE_READ in config:
        cg.add(var.set_command_mode_read(config[CONF_COMMAND_MODE_READ]))
    if CONF_COMMAND_MODE_WRITE in config:
        cg.add(var.set_command_mode_write(config[CONF_COMMAND_MODE_WRITE]))
    if CONF_FRAME_FORMAT in config:
        if config[CONF_FRAME_FORMAT] == "auto":
            cg.add(var.set_frame_format_auto())
        else:
            cg.add(var.set_frame_format(FRAME_FORMATS[config[CONF_FRAME_FORMAT]]))
    if config[CONF_HM_TRANSMIT_FRAMING] == "hm":
        cg.add(var.set_hm_transmit_framing(True))
    cg.add(var.set_fan_levels(config[CONF_FAN_LEVELS]))
    if CONF_FILTER_FRAMES in config:
        cg.add(var.set_filter_frames(config[CONF_FILTER_FRAMES]))
    if CONF_PACKET_MIN_WAIT in config:
        cg.add(var.set_packet_min_wait(cg.uint32(config[CONF_PACKET_MIN_WAIT])))
    if CONF_AUTORESET_ERRORS in config:
        cg.add(var.set_autoreset_errors(config[CONF_AUTORESET_ERRORS]))
    if CONF_HARDWARE_UART_RX_PIN in config:
        cg.add(var.set_hardware_uart_rx_pin(config[CONF_HARDWARE_UART_RX_PIN]))
    if CONF_HARDWARE_UART_PARITY in config:
        cg.add(var.set_hardware_uart_parity(config[CONF_HARDWARE_UART_PARITY]))
    if CONF_INTERRUPTIBLE_TX in config:
        tx = config[CONF_INTERRUPTIBLE_TX]
        cg.add_define("USE_TOSHIBA_AB_INTERRUPTIBLE_TX")
        # Use the library bundled with the ESP8266 Arduino framework.
        cg.add_library("EspSoftwareSerial", None)
        pin = await cg.get_variable(tx["pin"][CONF_ID])
        cg.add(var.set_interruptible_tx_pin(pin))
        serial_config = f'SWSERIAL_{tx["data_bits"]}{tx["parity"][0]}{tx["stop_bits"]}'
        cg.add(var.set_interruptible_tx_config(cg.RawExpression(f"EspSoftwareSerial::{serial_config}")))

    if CONF_CONNECTED in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_CONNECTED])
        cg.add(var.set_connected_binary_sensor(sens))

    if CONF_FAILED_CRCS in config:
        sens = await sensor.new_sensor(config[CONF_FAILED_CRCS])
        cg.add(var.set_failed_crcs_sensor(sens))

    noise_rate = await sensor.new_sensor(config[CONF_NOISE_RATE])
    cg.add(var.set_noise_rate_sensor(noise_rate))
    if CONF_RX_ERROR_EVENTS in config:
        sens = await sensor.new_sensor(config[CONF_RX_ERROR_EVENTS])
        cg.add(var.set_rx_error_events_sensor(sens))
    if CONF_RX_ERROR_EVENTS_TX in config:
        sens = await sensor.new_sensor(config[CONF_RX_ERROR_EVENTS_TX])
        cg.add(var.set_rx_error_events_tx_sensor(sens))
    if CONF_TX_ECHO_MISMATCHES in config:
        sens = await sensor.new_sensor(config[CONF_TX_ECHO_MISMATCHES])
        cg.add(var.set_tx_echo_mismatches_sensor(sens))
    crc_rate = await sensor.new_sensor(config[CONF_CRC_FAILURES_5MIN])
    cg.add(var.set_crc_failures_5min_sensor(crc_rate))
    indoor_count = await text_sensor.new_text_sensor(config[CONF_INDOOR_UNIT_COUNT])
    cg.add(var.set_indoor_unit_count_text_sensor(indoor_count))
    indoor_units = await text_sensor.new_text_sensor(config[CONF_INDOOR_UNITS])
    cg.add(var.set_indoor_units_text_sensor(indoor_units))
    remote_count = await text_sensor.new_text_sensor(config[CONF_REMOTE_COUNT])
    cg.add(var.set_remote_count_text_sensor(remote_count))
    remote_addresses = await text_sensor.new_text_sensor(config[CONF_REMOTE_ADDRESSES])
    cg.add(var.set_remote_addresses_text_sensor(remote_addresses))

    if CONF_VENT in config:
        sw = await switch.new_switch(config[CONF_VENT], var)
        cg.add(var.set_vent_switch(sw))
    if CONF_READ_ONLY_SWITCH in config:
        sw = await switch.new_switch(config[CONF_READ_ONLY_SWITCH], var)
        cg.add(var.set_read_only_switch(sw))
    if CONF_ZONE1_SWITCH in config:
        sw = await switch.new_switch(config[CONF_ZONE1_SWITCH], var)
        cg.add(var.set_zone1_switch(sw))
    if CONF_DHW_BOOST in config:
        sw = await switch.new_switch(config[CONF_DHW_BOOST], var)
        cg.add(var.set_dhw_boost_switch(sw))
    if CONF_ANTIBACTERIA in config:
        sw = await switch.new_switch(config[CONF_ANTIBACTERIA], var)
        cg.add(var.set_antibacteria_switch(sw))

    if CONF_FROST_PROTECTION in config:
        sw = await switch.new_switch(config[CONF_FROST_PROTECTION], var)
        cg.add(var.set_frost_protection_switch(sw))

    if CONF_NIGHT_SETBACK in config:
        sw = await switch.new_switch(config[CONF_NIGHT_SETBACK], var)
        cg.add(var.set_night_setback_switch(sw))
    if CONF_SILENT_MODE in config:
        sw = await switch.new_switch(config[CONF_SILENT_MODE], var)
        cg.add(var.set_silent_mode_switch(sw))

    if CONF_ON_DATA_RECEIVED in config:
        for on_data_received in config.get(CONF_ON_DATA_RECEIVED, []):
            data_trigger = cg.new_Pvariable(on_data_received[CONF_TRIGGER_ID], var)
            await automation.build_automation(
                data_trigger, [(cg.std_vector.template(cg.uint8), "x")], on_data_received
            )
    if CONF_AUTONOMOUS in config:
        cg.add(var.set_autonomous(config[CONF_AUTONOMOUS]))
    cg.add(var.set_always_report_temperature(config[CONF_ALWAYS_REPORT_TEMPERATURE]))
    if config.get(CONF_FRAME_FORMAT, "auto") in ("auto", "normal", "hm", "tu2c"):
        intake = await sensor.new_sensor(config[CONF_INTAKE_AIR_TEMPERATURE])
        cg.add(var.set_intake_air_temperature_sensor(intake))
    unit = MONITOR_UNITS[config.get(CONF_MONITOR_TEMPERATURE_UNIT, "legacy")]
    if unit != 0:
        cg.add(var.set_monitor_temperature_unit(unit))
    if config.get(CONF_MONITOR_CODE_TABLE) == "vrf_u_series":
        cg.add(var.set_monitor_code_table_vrf(True))
    rng = config.get(CONF_INTAKE_AIR_VALID_RANGE)
    if rng is not None and (rng[CONF_MIN], rng[CONF_MAX]) != (0.0, 45.0):
        cg.add(var.set_intake_air_valid_range(
            -1000.0 if rng[CONF_MIN] is None else rng[CONF_MIN], 1000.0 if rng[CONF_MAX] is None else rng[CONF_MAX]))
    if CONF_MONITOR_SCAN in config:
        scan = config[CONF_MONITOR_SCAN]
        cg.add_define("USE_TOSHIBA_AB_MONITOR_SCAN")
        await button.new_button(scan[CONF_BUTTON], var, False)
        if CONF_STOP_BUTTON in scan:
            await button.new_button(scan[CONF_STOP_BUTTON], var, True)
        for key, source in E8_SCAN_BUTTONS.items():
            if key in scan:
                await button.new_button(scan[key], var, getattr(ReadSource, source))
        if CONF_QUIET_TIME in scan:
            cg.add_define("USE_TOSHIBA_AB_SCAN_QUIET")
            cg.add(var.set_monitor_scan_quiet_time(scan[CONF_QUIET_TIME].total_milliseconds))
        if CONF_MAX_PAUSE in scan:
            cg.add_define("USE_TOSHIBA_AB_SCAN_PAUSE")
            cg.add(var.set_monitor_scan_max_pause(scan[CONF_MAX_PAUSE].total_milliseconds))
        if scan[CONF_MEMORY_SCAN]:
            cg.add_define("USE_TOSHIBA_AB_MEMORY_SCAN")
        if CONF_PROGRESS in scan:
            progress = await text_sensor.new_text_sensor(scan[CONF_PROGRESS])
            cg.add(var.set_monitor_scan_progress(progress))
        if (scan[CONF_FIRST_CODE], scan[CONF_LAST_CODE]) != (0x00, 0xFE):
            cg.add(var.set_monitor_scan_range(scan[CONF_FIRST_CODE], scan[CONF_LAST_CODE]))
        if (scan[CONF_REPLY_TIMEOUT].total_milliseconds, scan[CONF_SPACING].total_milliseconds) != (5000, 1000):
            cg.add(var.set_monitor_scan_timing(
                scan[CONF_REPLY_TIMEOUT].total_milliseconds, scan[CONF_SPACING].total_milliseconds))
    if CONF_WATCH in config:
        watch = config[CONF_WATCH]
        cg.add_define("USE_TOSHIBA_AB_WATCH")
        cg.add(var.set_watch_switch(await switch.new_switch(watch[CONF_SWITCH])))
        cg.add(var.set_watch_interval(watch[CONF_INTERVAL].total_milliseconds))
        for key, source in READ_SOURCES.items():
            for number in watch[key]:
                cg.add(var.add_watch(getattr(ReadSource, source), number))
    if CONF_SNAPSHOT in config:
        snapshot = config[CONF_SNAPSHOT]
        cg.add_define("USE_TOSHIBA_AB_SNAPSHOT")
        cg.add_define("USE_TOSHIBA_AB_MONITOR_SCAN")  # the scan engine
        if CONF_BUTTON in snapshot:
            await button.new_button(snapshot[CONF_BUTTON], var)
        if CONF_SWITCH in snapshot:
            cg.add(var.set_snapshot_switch(await switch.new_switch(snapshot[CONF_SWITCH])))
        cg.add(var.set_snapshot_interval(snapshot[CONF_INTERVAL].total_milliseconds))
        cg.add(var.set_snapshot_quiet_time(snapshot[CONF_QUIET_TIME].total_milliseconds))
        for key, source in READ_SOURCES.items():
            for number in snapshot[key]:
                cg.add(var.add_snapshot(getattr(ReadSource, source), number))
    if config.get(CONF_RESTORE_POWER_AFTER_SETTING_MODE) or any(
        key in config for key in (CONF_SETTING_MODE, CONF_RESTORE_POWER_SWITCH, CONF_SETTING_MODE_HINT, CONF_SNAPSHOT)
    ) or any(key in config.get(CONF_MONITOR_SCAN, {}) for key in E8_SCAN_BUTTONS) or config.get(
        CONF_MONITOR_SCAN, {}
    ).get(CONF_MEMORY_SCAN):
        cg.add(var.set_setting_mode_guard(True))
    if CONF_SETTING_MODE in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_SETTING_MODE])
        cg.add(var.set_setting_mode_binary_sensor(sens))
    if CONF_SETTING_MODE_SETTLE_TIME in config and config[CONF_SETTING_MODE_SETTLE_TIME].total_milliseconds != 60000:
        cg.add(var.set_setting_mode_settle_time(config[CONF_SETTING_MODE_SETTLE_TIME].total_milliseconds))
    if config.get(CONF_RESTORE_POWER_AFTER_SETTING_MODE, False):
        cg.add(var.set_restore_power_after_setting_mode(True))
    if CONF_UNCOMMANDED_OFF_WINDOW in config and config[CONF_UNCOMMANDED_OFF_WINDOW].total_milliseconds != 1200000:
        cg.add(var.set_uncommanded_off_window(config[CONF_UNCOMMANDED_OFF_WINDOW].total_milliseconds))
    if CONF_RESTORE_POWER_SWITCH in config:
        sw = await switch.new_switch(config[CONF_RESTORE_POWER_SWITCH], var)
        cg.add(var.set_restore_power_switch(sw))
    if CONF_SETTING_MODE_HINT in config:
        # The hint's freshness comes from a filter that sees every received value.
        cg.add_define("USE_BINARY_SENSOR_FILTER")
        hint = await cg.get_variable(config[CONF_SETTING_MODE_HINT])
        cg.add(var.set_setting_mode_hint(hint))
    if CONF_SETTING_MODE_HINT_STATUS in config:
        status = await cg.get_variable(config[CONF_SETTING_MODE_HINT_STATUS])
        cg.add(var.set_setting_mode_hint_status(status))
    if CONF_READ_ONLY in config:
        cg.add(var.set_read_only(config[CONF_READ_ONLY]))
    if CONF_PING in config:
        cg.add(var.set_ping_enabled(config[CONF_PING]))
    
    if any(key in config for key in LIMIT_KEYS):
        cg.add_define("USE_TOSHIBA_AB_SETPOINT_LIMITS")
        cg.add(var.set_setpoint_limits(*[config.get(key, float("nan")) for key in LIMIT_KEYS]))
        if config[CONF_ENFORCE_LIMITS]:
            cg.add(var.set_enforce_setpoint_limits_on_status(True))
    if CONF_FUNCTIONS in config:
        cg.add_define("USE_TOSHIBA_AB_FUNCTIONS")
        functions = config[CONF_FUNCTIONS]
        for key, index in FUNCTION_INDEX.items():
            if key in functions:
                sw = await switch.new_switch(functions[key], var, index)
                cg.add(var.set_function_switch(index, sw))
        if CONF_RESEND_INTERVAL in functions.get(CONF_NIGHT_OPERATION, {}):
            cg.add(var.set_night_operation_resend_interval(
                functions[CONF_NIGHT_OPERATION][CONF_RESEND_INTERVAL].total_milliseconds))
        if CONF_ENERGY_SAVING_PERCENT in functions:
            sens = await sensor.new_sensor(functions[CONF_ENERGY_SAVING_PERCENT])
            cg.add(var.set_energy_saving_percent_sensor(sens))

    if CONF_FILTER_ALERT in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_FILTER_ALERT])
        cg.add(var.set_filter_alert_sensor(sens))
    if CONF_MODE_CONFLICT in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_MODE_CONFLICT])
        cg.add(var.set_mode_conflict_binary_sensor(sens))
    if CONF_PREHEATING in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_PREHEATING])
        cg.add(var.set_preheating_binary_sensor(sens))
    if CONF_LOUVER_SWING in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_LOUVER_SWING])
        cg.add(var.set_louver_swing_binary_sensor(sens))
    if CONF_LOUVER_POSITION in config:
        sens = await sensor.new_sensor(config[CONF_LOUVER_POSITION])
        cg.add(var.set_louver_position_sensor(sens))
    if CONF_FAN_STEP in config:
        sens = await sensor.new_sensor(config[CONF_FAN_STEP])
        cg.add(var.set_fan_step_sensor(sens))
    if CONF_REMOTE_SENSOR_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_REMOTE_SENSOR_TEMPERATURE])
        cg.add(var.set_remote_sensor_temperature_sensor(sens))

    # Estia sensors
    if CONF_ZONE1_WATER_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_ZONE1_WATER_TEMPERATURE])
        cg.add(var.set_zone1_water_temp_sensor(sens))
    if CONF_ZONE1_TARGET_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_ZONE1_TARGET_TEMPERATURE])
        cg.add(var.set_zone1_target_temperature_sensor(sens))

    if CONF_SUCTION_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_SUCTION_TEMPERATURE])
        cg.add(var.set_suction_temperature_sensor(sens))
    if CONF_OUTDOOR_COIL_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_OUTDOOR_COIL_TEMPERATURE])
        cg.add(var.set_outdoor_coil_temperature_sensor(sens))
    if CONF_OUTDOOR_PIPE_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_OUTDOOR_PIPE_TEMPERATURE])
        cg.add(var.set_outdoor_pipe_temperature_sensor(sens))
    if CONF_LOW_PRESSURE in config:
        sens = await sensor.new_sensor(config[CONF_LOW_PRESSURE])
        cg.add(var.set_low_pressure_sensor(sens))
    if CONF_WATER_FLOW in config:
        sens = await sensor.new_sensor(config[CONF_WATER_FLOW])
        cg.add(var.set_water_flow_sensor(sens))
    if CONF_COMPRESSOR_FREQUENCY in config:
        sens = await sensor.new_sensor(config[CONF_COMPRESSOR_FREQUENCY])
        cg.add(var.set_compressor_frequency_sensor(sens))
    if CONF_FAN_SPEED in config:
        sens = await sensor.new_sensor(config[CONF_FAN_SPEED])
        cg.add(var.set_fan_speed_sensor(sens))
    if CONF_MIXING_VALVE_POSITION in config:
        sens = await sensor.new_sensor(config[CONF_MIXING_VALVE_POSITION])
        cg.add(var.set_mixing_valve_position_sensor(sens))
    if CONF_WATERPUMP_DUTY in config:
        sens = await sensor.new_sensor(config[CONF_WATERPUMP_DUTY])
        cg.add(var.set_waterpump_duty_sensor(sens))
    if CONF_DHW_COMPRESSOR_HOURS in config:
        sens = await sensor.new_sensor(config[CONF_DHW_COMPRESSOR_HOURS])
        cg.add(var.set_dhw_compressor_hours_sensor(sens))

    if CONF_DHW_CURRENT_TEMPERATURE in config:
        dhw_current_sens = await sensor.new_sensor(config[CONF_DHW_CURRENT_TEMPERATURE])
        cg.add(var.set_dhw_current_temp_sensor(dhw_current_sens))
    for config_key, setter in (
        (CONF_COMPRESSOR_DISCHARGE_TEMPERATURE, var.set_compressor_discharge_temp_sensor),
        (CONF_CONDENSER_TEMPERATURE, var.set_condenser_temp_sensor),
        (CONF_WATER_INLET_TEMPERATURE, var.set_water_inlet_temp_sensor),
        (CONF_WATER_OUTLET_TEMPERATURE, var.set_water_outlet_temp_sensor),
        (CONF_WATER_HEATER_OUTLET_TEMPERATURE, var.set_water_heater_outlet_temp_sensor),
        (CONF_ZONE2_WATER_TEMPERATURE, var.set_zone2_water_temp_sensor),
    ):
        if config_key in config:
            sens = await sensor.new_sensor(config[config_key])
            cg.add(setter(sens))
    for config_key, setter in (
        (CONF_DHW_COMPRESSOR_ACTIVE, var.set_dhw_compressor_active_binary_sensor),
        (CONF_DHW_RESISTOR_ACTIVE, var.set_dhw_resistor_active_binary_sensor),
        (CONF_WATERPUMP_ACTIVE, var.set_waterpump_active_binary_sensor),
        (CONF_HEATING_COOLING_COMPRESSOR_ACTIVE, var.set_heating_cooling_compressor_active_binary_sensor),
        (CONF_HEATING_RESISTOR_ACTIVE, var.set_heating_resistor_active_binary_sensor),
        (CONF_HEATING_EXTERNAL_BOOSTER_ACTIVE, var.set_heating_external_booster_active_binary_sensor),
        (CONF_TEST_MODE_ACTIVE, var.set_test_mode_active_binary_sensor),
    ):
        if config_key in config:
            sens = await binary_sensor.new_binary_sensor(config[config_key])
            cg.add(setter(sens))
    if CONF_REMOTE_ERROR in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_REMOTE_ERROR])
        cg.add(var.set_remote_error_binary_sensor(sens))
    if CONF_FAULT_CODE in config:
        sens = await text_sensor.new_text_sensor(config[CONF_FAULT_CODE])
        cg.add(var.set_fault_code_text_sensor(sens))
    if CONF_FAULT_ACTIVE in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_FAULT_ACTIVE])
        cg.add(var.set_fault_active_binary_sensor(sens))
    if CONF_OUTDOOR_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_OUTDOOR_TEMPERATURE])
        cg.add(var.set_outdoor_temp_sensor(sens))
    if CONF_DHW_SETPOINT in config:
        sens = await sensor.new_sensor(config[CONF_DHW_SETPOINT])
        cg.add(var.set_dhw_setpoint_sensor(sens))
    if CONF_ZONE1_SETPOINT in config:
        sens = await sensor.new_sensor(config[CONF_ZONE1_SETPOINT])
        cg.add(var.set_zone1_setpoint_sensor(sens))
    if CONF_ZONE2_SETPOINT in config:
        sens = await sensor.new_sensor(config[CONF_ZONE2_SETPOINT])
        cg.add(var.set_zone2_setpoint_sensor(sens))
    if CONF_TEMP1 in config:
        sens = await sensor.new_sensor(config[CONF_TEMP1])
        cg.add(var.set_temp1_sensor(sens))
    if CONF_TEMP2 in config:
        sens = await sensor.new_sensor(config[CONF_TEMP2])
        cg.add(var.set_temp2_sensor(sens))
    if CONF_TEMP3 in config:
        sens = await sensor.new_sensor(config[CONF_TEMP3])
        cg.add(var.set_temp3_sensor(sens))
    if CONF_TEMP4 in config:
        sens = await sensor.new_sensor(config[CONF_TEMP4])
        cg.add(var.set_temp4_sensor(sens))
    if CONF_TEMP5 in config:
        sens = await sensor.new_sensor(config[CONF_TEMP5])
        cg.add(var.set_temp5_sensor(sens))
    if CONF_TEMP6 in config:
        sens = await sensor.new_sensor(config[CONF_TEMP6])
        cg.add(var.set_temp6_sensor(sens))
    if CONF_COMPRESSOR_HOURS in config:
        sens = await sensor.new_sensor(config[CONF_COMPRESSOR_HOURS])
        cg.add(var.set_compressor_hours_sensor(sens))
    if CONF_WATERPUMP_HOURS in config:
        sens = await sensor.new_sensor(config[CONF_WATERPUMP_HOURS])
        cg.add(var.set_waterpump_hours_sensor(sens))
    if CONF_BACKUP_HEATER_HOURS in config:
        sens = await sensor.new_sensor(config[CONF_BACKUP_HEATER_HOURS])
        cg.add(var.set_backup_heater_hours_sensor(sens))
    if CONF_DEMAND_ENABLED in config:
        cg.add(var.set_demand_enabled(config[CONF_DEMAND_ENABLED]))
    if CONF_DEMAND in config:
        sens = await sensor.new_sensor(config[CONF_DEMAND])
        cg.add(var.set_demand_sensor(sens))
    
    for item in config.get(CONF_SENSORS, []):
        sens = await sensor.new_sensor(item["sensor"])  # creates the Sensor with name/units/etc.
        scale = item.get(CONF_SCALE, 1.0)
        mode, factor = MONITOR_SCALES[scale] if isinstance(scale, str) else (0, scale)
        args = [item[CONF_ADDRESS], factor, cg.uint32(item[CONF_INTERVAL]), sens, mode]
        if item[CONF_SOURCE] != "monitor":
            args += [getattr(ReadSource, READ_SOURCES[item[CONF_SOURCE]]),
                     item.get(CONF_FIRST_BYTE, 0), item.get(CONF_BYTE_COUNT, 0)]
        cg.add(var.add_polled_sensor(*args))
        if CONF_VALID_RANGE in item:
            rng = item[CONF_VALID_RANGE]
            cg.add(var.set_last_polled_sensor_valid_range(
                cg.RawExpression("NAN") if rng[CONF_MIN] is None else rng[CONF_MIN],
                cg.RawExpression("NAN") if rng[CONF_MAX] is None else rng[CONF_MAX]))

    # Periodically report a local ESPHome temperature sensor to the AC as "remote temp"
    if (rst := config.get(CONF_REPORT_SENSOR_TEMP)) is not None:
        src = await cg.get_variable(rst[CONF_SENSOR])
        cg.add(var.set_ext_temp_source(src))
        cg.add(var.set_ext_temp_enabled(rst["enforce_use"]))
        cg.add(var.set_ext_temp_interval(cg.uint32(rst[CONF_INTERVAL])))
        cg.add(var.set_ext_temp_sensor_name(rst[CONF_SENSOR].id))


@automation.register_action(
    "toshiba_ab.send_raw_frame",
    ToshibaAbSendRawFrameAction,
    cv.Schema(
        {
            cv.Required(CONF_ID): cv.use_id(ToshibaAbClimate),
            cv.Required(CONF_FRAME): cv.templatable(cv.string_strict),
        }
    ),
    **RAW_FRAME_ACTION_OPTIONS,
)
async def to_code_send_raw_frame(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg, await cg.get_variable(config[CONF_ID]))
    template_ = await cg.templatable(config[CONF_FRAME], args, cg.std_string)
    cg.add(var.set_frame(template_))
    return var
