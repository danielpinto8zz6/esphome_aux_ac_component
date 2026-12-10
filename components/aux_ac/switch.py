import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import switch
from .climate import AirCon, aux_ac_ns

DEPENDENCIES = ["climate"]

CONF_AUX_AC_ID = "aux_ac_id"
CONF_DISPLAY = "display"
CONF_POWER_LIMIT = "power_limit"
CONF_HEALTH = "health"
CONF_ANTIFUNGUS = "antifungus"
CONF_CLEAN = "clean"

AirConDisplaySwitch = aux_ac_ns.class_("AirConDisplaySwitch", switch.Switch)
AirConPowerLimitSwitch = aux_ac_ns.class_("AirConPowerLimitSwitch", switch.Switch)
AirConHealthSwitch = aux_ac_ns.class_("AirConHealthSwitch", switch.Switch)
AirConAntifungusSwitch = aux_ac_ns.class_("AirConAntifungusSwitch", switch.Switch)
AirConCleanSwitch = aux_ac_ns.class_("AirConCleanSwitch", switch.Switch)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_AUX_AC_ID): cv.use_id(AirCon),
        cv.Optional(CONF_DISPLAY): switch.switch_schema(
            AirConDisplaySwitch,
            icon="mdi:clock-digital",
            default_restore_mode="DISABLED",
        ),
        cv.Optional(CONF_POWER_LIMIT): switch.switch_schema(
            AirConPowerLimitSwitch,
            icon="mdi:meter-electric-outline",
            default_restore_mode="DISABLED",
        ),
        cv.Optional(CONF_HEALTH): switch.switch_schema(
            AirConHealthSwitch,
            icon="mdi:air-filter",
            default_restore_mode="DISABLED",
        ),
        cv.Optional(CONF_ANTIFUNGUS): switch.switch_schema(
            AirConAntifungusSwitch,
            icon="mdi:mushroom-off-outline",
            default_restore_mode="DISABLED",
        ),
        cv.Optional(CONF_CLEAN): switch.switch_schema(
            AirConCleanSwitch,
            icon="mdi:broom",
            default_restore_mode="DISABLED",
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_AUX_AC_ID])

    if conf := config.get(CONF_DISPLAY):
        sw = await switch.new_switch(conf, parent)
        cg.add(parent.set_display_switch(sw))

    if conf := config.get(CONF_POWER_LIMIT):
        sw = await switch.new_switch(conf, parent)
        cg.add(parent.set_power_limit_switch(sw))

    if conf := config.get(CONF_HEALTH):
        sw = await switch.new_switch(conf, parent)
        cg.add(parent.set_health_switch(sw))

    if conf := config.get(CONF_ANTIFUNGUS):
        sw = await switch.new_switch(conf, parent)
        cg.add(parent.set_antifungus_switch(sw))

    if conf := config.get(CONF_CLEAN):
        sw = await switch.new_switch(conf, parent)
        cg.add(parent.set_clean_switch(sw))
