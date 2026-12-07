import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import CONF_ID, CONF_MAX_VALUE, CONF_MIN_VALUE, CONF_STEP

from .climate import ToshibaAbClimate, toshiba_ab_ns

CONF_TOSHIBA_AB_ID = "toshiba_ab_id"
CONF_DN = "dn"

SAFETY_CRITICAL_DNS = frozenset({0x6BC, 0x6BD, 0x6D2})

ToshibaAbEstiaDnNumber = toshiba_ab_ns.class_(
    "ToshibaAbEstiaDnNumber", number.Number, cg.PollingComponent
)


def validate_min_max(config):
    if config[CONF_MAX_VALUE] <= config[CONF_MIN_VALUE]:
        raise cv.Invalid("max_value must be greater than min_value")
    if config[CONF_MIN_VALUE] < 0:
        if config[CONF_MIN_VALUE] < -128 or config[CONF_MAX_VALUE] > 127:
            raise cv.Invalid("signed dn values must stay within -128..127")
    elif config[CONF_MAX_VALUE] > 255:
        raise cv.Invalid("dn values must stay within 0..255")
    return config


def validate_dn(config):
    if config[CONF_DN] > 0x0FFF:
        raise cv.Invalid("dn must be a 12-bit code (0x000-0xFFF)")
    if config[CONF_DN] in SAFETY_CRITICAL_DNS:
        raise cv.Invalid(
            f"dn 0x{config[CONF_DN]:03X} is safety-critical and cannot be "
            "exposed as a writable number"
        )
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(ToshibaAbEstiaDnNumber)
    .extend(
        {
            cv.GenerateID(CONF_TOSHIBA_AB_ID): cv.use_id(ToshibaAbClimate),
            cv.Required(CONF_DN): cv.hex_uint16_t,
            cv.Optional(CONF_MIN_VALUE, default=0.0): cv.float_,
            cv.Optional(CONF_MAX_VALUE, default=255.0): cv.float_,
            cv.Optional(CONF_STEP, default=1.0): cv.positive_float,
        }
    )
    .extend(cv.polling_component_schema("never")),
    validate_min_max,
    validate_dn,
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
