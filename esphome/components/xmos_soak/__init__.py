"""Test component: logs the state of the XMOS chip and the level of both microphone channels."""

import esphome.codegen as cg
from esphome.components import microphone, voice_kit
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_MICROPHONE

DEPENDENCIES = ["voice_kit", "microphone"]

CONF_VOICE_KIT_ID = "voice_kit_id"
CONF_POLL_INTERVAL = "poll_interval"
CONF_STATUS_INTERVAL = "status_interval"

xmos_soak_ns = cg.esphome_ns.namespace("xmos_soak")
XmosSoak = xmos_soak_ns.class_("XmosSoak", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(XmosSoak),
        cv.Required(CONF_VOICE_KIT_ID): cv.use_id(voice_kit.VoiceKit),
        cv.Required(CONF_MICROPHONE): cv.use_id(microphone.Microphone),
        cv.Optional(CONF_POLL_INTERVAL, default="2s"): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_STATUS_INTERVAL, default="60s"): cv.positive_time_period_milliseconds,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_voice_kit(await cg.get_variable(config[CONF_VOICE_KIT_ID])))
    cg.add(var.set_microphone(await cg.get_variable(config[CONF_MICROPHONE])))
    cg.add(var.set_poll_interval(config[CONF_POLL_INTERVAL]))
    cg.add(var.set_status_interval(config[CONF_STATUS_INTERVAL]))
