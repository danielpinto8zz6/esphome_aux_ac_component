import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import select
from .climate import AirCon, aux_ac_ns

DEPENDENCIES = ["climate"]

CONF_AUX_AC_ID = "aux_ac_id"
CONF_VLOUVER = "vlouver"

VLOUVER_OPTIONS = [
    "Swing",
    "Stop",
    "Top",
    "Middle Above",
    "Middle",
    "Middle Below",
    "Bottom",
]

AirConVLouverSelect = aux_ac_ns.class_("AirConVLouverSelect", select.Select)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_AUX_AC_ID): cv.use_id(AirCon),
        cv.Optional(CONF_VLOUVER): select.select_schema(
            AirConVLouverSelect,
            icon="mdi:compare-vertical",
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_AUX_AC_ID])

    if conf := config.get(CONF_VLOUVER):
        sel = await select.new_select(conf, parent, options=VLOUVER_OPTIONS)
        cg.add(parent.set_vlouver_select(sel))
