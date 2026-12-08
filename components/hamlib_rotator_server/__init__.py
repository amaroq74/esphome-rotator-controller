import esphome.codegen as cg
from esphome.components import sensor, binary_sensor
from esphome.components.rotator_controller import RotatorController
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    CONF_PORT,
    STATE_CLASS_MEASUREMENT,
    DEVICE_CLASS_CONNECTIVITY,
    ENTITY_CATEGORY_DIAGNOSTIC
)

AUTO_LOAD = ["socket", "binary_sensor"]
DEPENDENCIES = ["network", "rotator_controller"]

hamlib_rotator_server_ns = cg.esphome_ns.namespace("hamlib_rotator_server")
HamlibRotatorServer = hamlib_rotator_server_ns.class_("HamlibRotatorServer", cg.Component)

CONF_NET_AZ_SENSOR  = "net_az_sensor"
CONF_NET_EL_SENSOR  = "net_el_sensor"
CONF_SERVER_PORT    = "server_port"
CONF_STATE_SENSOR   = "state_sensor"
CONF_ROTATOR_ID     = "rotator_id"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(HamlibRotatorServer),
        cv.Required(CONF_ROTATOR_ID): cv.use_id(RotatorController),
        cv.Optional(
            CONF_NET_AZ_SENSOR,
            default={ CONF_NAME: "Network AZ",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_NET_EL_SENSOR,
            default={ CONF_NAME: "Network EL",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_STATE_SENSOR,
            default={ CONF_NAME: "Network State",}
        ): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_SERVER_PORT, default=4533): cv.port,
    }
).extend(cv.COMPONENT_SCHEMA)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    rotator = await cg.get_variable(config[CONF_ROTATOR_ID])
    cg.add(var.set_rotator(rotator))

    netAzSensor = await sensor.new_sensor(config[CONF_NET_AZ_SENSOR])
    cg.add(var.set_netAz_sensor(netAzSensor))

    netElSensor = await sensor.new_sensor(config[CONF_NET_EL_SENSOR])
    cg.add(var.set_netEl_sensor(netElSensor))

    stateSensor = await binary_sensor.new_binary_sensor(config[CONF_STATE_SENSOR])
    cg.add(var.set_state_sensor(stateSensor))

    cg.add(var.set_server_port(config[CONF_SERVER_PORT]))
