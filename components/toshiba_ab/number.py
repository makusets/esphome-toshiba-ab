import math

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import CONF_ID, CONF_MAX_VALUE, CONF_MIN_VALUE, CONF_STEP

from .climate import ToshibaAbClimate, toshiba_ab_ns

CONF_TOSHIBA_AB_ID = "toshiba_ab_id"
CONF_DN = "dn"

SAFETY_CRITICAL_DNS = frozenset({0x6BC, 0x6BD, 0x6D2})

# Supported writable A0/R32 service codes and the numeric domain from the
# Toshiba service manual DN table. DN 0x1A has a model-dependent upper
# bound (55 or 65); the fresh device range narrows it on every write.
DN_WRITE_SPECS = {
    0x09: (40, 80, False),    # DHW boost target
    0x1A: (37, 65, False),    # Zone 1 heating upper limit
    0x20: (20, 45, False),    # Normal DHW start
    0x21: (40, 65, False),    # DHW heat-pump stop temperature
    0x22: (-40, 20, True),    # Outdoor priority crossover
    0x25: (0, 15, False),     # Cold-weather DHW compensation
    0x27: (-5, 5, True),      # Heating curve shift
}

ToshibaAbEstiaDnNumber = toshiba_ab_ns.class_(
    "ToshibaAbEstiaDnNumber", number.Number, cg.PollingComponent
)


def validate_min_max(config):
    low, high, is_signed = DN_WRITE_SPECS[config[CONF_DN]]
    minimum = config.setdefault(CONF_MIN_VALUE, float(low))
    maximum = config.setdefault(CONF_MAX_VALUE, float(high))
    if not math.isfinite(minimum) or not math.isfinite(maximum):
        raise cv.Invalid("dn min_value and max_value must be finite")
    if not minimum.is_integer() or not maximum.is_integer() or not config[CONF_STEP].is_integer():
        raise cv.Invalid("DN min_value, max_value and step must be whole numbers")
    if maximum <= minimum:
        raise cv.Invalid("max_value must be greater than min_value")

    if not is_signed and minimum < 0:
        raise cv.Invalid(
            f"dn 0x{config[CONF_DN]:03X} uses the unsigned range {low}..{high}; "
            "set min_value to zero or greater"
        )
    if minimum < low or maximum > high:
        raise cv.Invalid(
            f"dn 0x{config[CONF_DN]:03X} values must stay within {low}..{high}"
        )
    return config


def validate_dn(config):
    if config[CONF_DN] > 0x0FFF:
        raise cv.Invalid("dn must be a 12-bit code (0x000-0xFFF)")
    if config[CONF_DN] in SAFETY_CRITICAL_DNS:
        raise cv.Invalid(
            f"dn 0x{config[CONF_DN]:03X} is safety-critical and cannot be "
            "exposed as a writable number"
        )
    if config[CONF_DN] not in DN_WRITE_SPECS:
        raise cv.Invalid(
            f"dn 0x{config[CONF_DN]:03X} is not a supported writable service code; "
            "use toshiba_ab.read_dn for read-only diagnostics"
        )
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(ToshibaAbEstiaDnNumber)
    .extend(
        {
            cv.GenerateID(CONF_TOSHIBA_AB_ID): cv.use_id(ToshibaAbClimate),
            cv.Required(CONF_DN): cv.hex_uint16_t,
            cv.Optional(CONF_MIN_VALUE): cv.float_,
            cv.Optional(CONF_MAX_VALUE): cv.float_,
            cv.Optional(CONF_STEP, default=1.0): cv.positive_float,
        }
    )
    .extend(cv.polling_component_schema("never")),
    validate_dn,
    validate_min_max,
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_TOSHIBA_AB_ID])
    var = cg.new_Pvariable(config[CONF_ID], parent)
    await cg.register_component(var, config)
    await number.register_number(
        var,
        config,
        min_value=config[CONF_MIN_VALUE],
        max_value=config[CONF_MAX_VALUE],
        step=config[CONF_STEP],
    )
    cg.add(var.set_dn_code(config[CONF_DN]))
