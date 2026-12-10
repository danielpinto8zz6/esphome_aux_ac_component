import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import UNIT_PERCENT
from .climate import AC_POWER_LIMIT_MAX, AC_POWER_LIMIT_MIN, AirCon, aux_ac_ns

DEPENDENCIES = ["climate"]

CONF_AUX_AC_ID = "aux_ac_id"
CONF_POWER_LIMIT = "power_limit"

AirConPowerLimitNumber = aux_ac_ns.class_("AirConPowerLimitNumber", number.Number)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_AUX_AC_ID): cv.use_id(AirCon),
        cv.Optional(CONF_POWER_LIMIT): number.number_schema(
            AirConPowerLimitNumber,
            icon="mdi:meter-electric-outline",
            unit_of_measurement=UNIT_PERCENT,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_AUX_AC_ID])

    if conf := config.get(CONF_POWER_LIMIT):
        num = await number.new_number(
            conf,
            parent,
            min_value=AC_POWER_LIMIT_MIN,
            max_value=AC_POWER_LIMIT_MAX,
            step=1,
        )
        cg.add(parent.set_power_limit_number(num))
