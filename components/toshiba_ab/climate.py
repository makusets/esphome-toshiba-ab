import inspect

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
import esphome.final_validate as fv
from esphome.components import climate, uart, binary_sensor, sensor, select, switch, text_sensor, template
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    CONF_SENSOR,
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
AUTO_LOAD = ["climate", "binary_sensor", "sensor", "select", "switch", "text_sensor"]
CODEOWNERS = ["@muxa"]

toshiba_ab_ns = cg.esphome_ns.namespace("toshiba_ab")

CONF_CONNECTED = "connected"
CONF_WALL_MOUNTED_LOUVRE = "wall_mounted_louvre"
CONF_VENT = "vent"
CONF_READ_ONLY_SWITCH = "read_only_switch"
CONF_FAILED_CRCS = "failed_crcs"
CONF_NOISE_RATE = "noise_rate"
CONF_CRC_FAILURES_5MIN = "crc_failures_5min"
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
CONF_FILTER_FRAMES = "filter_frames"
CONF_FAN_LEVELS = "fan_levels"
CONF_PACKET_MIN_WAIT = "packet_min_wait"
CONF_AUTORESET_ERRORS = "autoreset_errors"
CONF_FRAME = "frame"

CONF_AUTONOMOUS = "autonomous"
CONF_ALWAYS_REPORT_TEMPERATURE = "always_report_temperature"
CONF_INTAKE_AIR_TEMPERATURE = "intake_air_temperature"
CONF_READ_ONLY = "read_only"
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
CONF_MANUAL_SENSOR_QUERY = "manual_sensor_query"
CONF_ZONE1_FC_LIMITS = "zone1_fc_limits"
CONF_ZONE1_FC_LIMITS_STATUS = "zone1_fc_limits_status"

#AC Sensors addresses

CONF_SENSORS = "sensors"
CONF_ADDRESS = "address"
CONF_SCALE = "scale"
CONF_INTERVAL = "interval"


SENSOR_ITEM_SCHEMA = cv.Schema({
    cv.Required(CONF_ADDRESS): cv.uint8_t,                           # sensor ID to query via 0x17
    cv.Optional(CONF_SCALE,   default=1.0): cv.float_,               # scale factor
    cv.Optional(CONF_INTERVAL, default="5min"): cv.positive_time_period_milliseconds,
    cv.Required("sensor"): sensor.sensor_schema(),                   # standard sensor schema (name, unit_of_measurement, etc.)
})

MANUAL_SENSOR_QUERY_SCHEMA = cv.Schema({
    cv.Optional("value"): sensor.sensor_schema(accuracy_decimals=0),
    **{cv.Optional(key): text_sensor.text_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC)
       for key in ("type", "code", "returned_code", "status", "raw")},
})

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
ToshibaAbQuerySensorAction = toshiba_ab_ns.class_("ToshibaAbQuerySensorAction", automation.Action)
ToshibaAbQueryFcAction = toshiba_ab_ns.class_("ToshibaAbQueryFcAction", automation.Action)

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
    if config.get(CONF_ZONE1_FC_LIMITS) and config.get(CONF_FRAME_FORMAT, "auto") != "estia":
        raise cv.Invalid("zone1_fc_limits requires frame_format: estia")
    if CONF_ZONE1_FC_LIMITS_STATUS in config and not config.get(CONF_ZONE1_FC_LIMITS):
        raise cv.Invalid("zone1_fc_limits_status requires zone1_fc_limits: true")
    if CONF_MANUAL_SENSOR_QUERY in config and config.get(CONF_FRAME_FORMAT, "auto") != "estia":
        raise cv.Invalid("manual_sensor_query requires frame_format: estia")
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
    if CONF_SILENT_MODE in config and config[CONF_FRAME_FORMAT] != "estia":
        raise cv.Invalid("silent_mode requires frame_format: estia (first-generation R410A)")
    if (CONF_FAULT_CODE in config or CONF_FAULT_ACTIVE in config) and config[CONF_FRAME_FORMAT] != "estia":
        raise cv.Invalid("fault_code and fault_active require frame_format: estia (first-generation R410A)")
    return config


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
        cv.Optional(CONF_MANUAL_SENSOR_QUERY): MANUAL_SENSOR_QUERY_SCHEMA,
        cv.Optional(CONF_ZONE1_FC_LIMITS, default=False): cv.boolean,
        cv.Optional(CONF_ZONE1_FC_LIMITS_STATUS): text_sensor.text_sensor_schema(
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
        cv.Optional(CONF_READ_ONLY, default=False): cv.boolean,
        cv.Optional(CONF_PING, default=True): cv.boolean,
        cv.Optional(CONF_SENSORS, default=[]): cv.ensure_list(SENSOR_ITEM_SCHEMA),
        cv.Optional(CONF_REPORT_SENSOR_TEMP): REPORT_SENSOR_TEMP_SCHEMA,
        cv.Optional(CONF_FILTER_ALERT): binary_sensor.binary_sensor_schema(),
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
    if CONF_READ_ONLY in config:
        cg.add(var.set_read_only(config[CONF_READ_ONLY]))
    if CONF_PING in config:
        cg.add(var.set_ping_enabled(config[CONF_PING]))
    
    if CONF_FILTER_ALERT in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_FILTER_ALERT])
        cg.add(var.set_filter_alert_sensor(sens))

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
    cg.add(var.set_zone1_fc_limits(config[CONF_ZONE1_FC_LIMITS]))
    if CONF_ZONE1_FC_LIMITS_STATUS in config:
        sens = await text_sensor.new_text_sensor(config[CONF_ZONE1_FC_LIMITS_STATUS])
        cg.add(var.set_zone1_fc_limits_status(sens))
    if CONF_MANUAL_SENSOR_QUERY in config:
        query = config[CONF_MANUAL_SENSOR_QUERY]
        if "value" in query:
            sens = await sensor.new_sensor(query["value"])
            cg.add(var.set_manual_sensor_query_value_sensor(sens))
        for key in ("type", "code", "returned_code", "status", "raw"):
            if key in query:
                sens = await text_sensor.new_text_sensor(query[key])
                cg.add(getattr(var, f"set_manual_sensor_query_{key}_text_sensor")(sens))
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
        cg.add(var.add_polled_sensor(item[CONF_ADDRESS], item[CONF_SCALE], cg.uint32(item[CONF_INTERVAL]), sens))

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


SERVICE_READ_SCHEMA = cv.Schema({
    cv.Required(CONF_ID): cv.use_id(ToshibaAbClimate),
    cv.Required(CONF_ADDRESS): cv.templatable(cv.hex_uint8_t),
})


@automation.register_action("toshiba_ab.query_sensor", ToshibaAbQuerySensorAction,
                            SERVICE_READ_SCHEMA, **RAW_FRAME_ACTION_OPTIONS)
async def to_code_query_sensor(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg, await cg.get_variable(config[CONF_ID]))
    cg.add(var.set_address(await cg.templatable(config[CONF_ADDRESS], args, cg.uint8)))
    return var


@automation.register_action("toshiba_ab.query_fc", ToshibaAbQueryFcAction,
                            SERVICE_READ_SCHEMA, **RAW_FRAME_ACTION_OPTIONS)
async def to_code_query_fc(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg, await cg.get_variable(config[CONF_ID]))
    cg.add(var.set_address(await cg.templatable(config[CONF_ADDRESS], args, cg.uint8)))
    return var
