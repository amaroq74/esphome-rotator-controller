import esphome.codegen as cg
from esphome.components import sensor, number, select, switch, output, text_sensor, i2c
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
)

ANTENNA_MODES = [
    "Stopped", "Network", "Manual", "Unwind", "Park",
    "Raise", "Lower", "RotateCW", "RotateCCW", "ResetWind",
]

AUTO_LOAD = ["number", "select", "switch", "text_sensor"]

rotator_controller_ns = cg.esphome_ns.namespace("rotator_controller")
RotatorController  = rotator_controller_ns.class_("RotatorController",  cg.PollingComponent, i2c.I2CDevice)
RotatorReqNumber   = rotator_controller_ns.class_("RotatorReqNumber",   number.Number,  cg.Component)
RotatorModeSelect  = rotator_controller_ns.class_("RotatorModeSelect",  select.Select,  cg.Component)
RotatorCalibSwitch = rotator_controller_ns.class_("RotatorCalibSwitch", switch.Switch,  cg.Component)

CONF_CUR_AZ_SENSOR  = "cur_az_sensor"
CONF_CUR_EL_SENSOR  = "cur_el_sensor"
CONF_SPD_AZ_SENSOR  = "spd_az_sensor"
CONF_SPD_EL_SENSOR  = "spd_el_sensor"
CONF_WIND_AZ_SENSOR = "wind_az_sensor"

CONF_AZ_FWD_OUTPUT  = "az_fwd_output"
CONF_AZ_REV_OUTPUT  = "az_rev_output"
CONF_EL_FWD_OUTPUT  = "el_fwd_output"
CONF_EL_REV_OUTPUT  = "el_rev_output"

CONF_RESET_COUNT_SENSOR  = "reset_count_sensor"
CONF_VALID_COUNT_SENSOR  = "valid_count_sensor"
CONF_ERROR_COUNT_SENSOR  = "error_count_sensor"
CONF_CALIB_COUNT_SENSOR  = "calib_count_sensor"
CONF_CALIB_STRING_SENSOR = "calib_string_sensor"

CONF_REQ_AZ_NUMBER = "req_az_number"
CONF_REQ_EL_NUMBER = "req_el_number"
CONF_MODE_SELECT   = "mode_select"
CONF_CALIB_SWITCH  = "calib_switch"

CONF_LSM303D_ADDRESS = "lsm303d_address"

CONF_REPORT_COUNT = "report_count"
CONF_ALPHA        = "alpha"
CONF_CAL_MD       = "cal_md"
CONF_CAL_ME       = "cal_me"
CONF_CAL_MS       = "cal_ms"
CONF_CAL_GE       = "cal_ge"
CONF_CAL_GS       = "cal_gs"

CONF_ERROR_MIN  = "error_min"
CONF_ERROR_MAX  = "error_max"
CONF_ERROR_GAIN = "error_gain"
CONF_MIN_SPEED  = "min_speed"
CONF_WIND_MAX   = "wind_max"

CAL_VEC_SCHEMA = cv.All(
    cv.ensure_list(cv.float_),
    cv.Length(min=3, max=3),
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(RotatorController),
        cv.Optional(
            CONF_CUR_AZ_SENSOR,
            default={ CONF_NAME: "Current AZ",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_CUR_EL_SENSOR,
            default={ CONF_NAME: "Current EL",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_SPD_AZ_SENSOR,
            default={ CONF_NAME: "Speed AZ",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_SPD_EL_SENSOR,
            default={ CONF_NAME: "Speed EL",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_WIND_AZ_SENSOR,
            default={ CONF_NAME: "Wind AZ",}
        ): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(
            CONF_RESET_COUNT_SENSOR,
            default={ CONF_NAME: "Reset Count",}
        ): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(
            CONF_VALID_COUNT_SENSOR,
            default={ CONF_NAME: "Valid Count",}
        ): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(
            CONF_ERROR_COUNT_SENSOR,
            default={ CONF_NAME: "Error Count",}
        ): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(
            CONF_CALIB_COUNT_SENSOR,
            default={ CONF_NAME: "Calib Count",}
        ): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(
            CONF_CALIB_STRING_SENSOR,
            default={ CONF_NAME: "Calib String",}
        ): text_sensor.text_sensor_schema(),
        cv.Optional(
            CONF_REQ_AZ_NUMBER,
            default={ CONF_NAME: "Request AZ" }
        ): number.number_schema(RotatorReqNumber),
        cv.Optional(
            CONF_REQ_EL_NUMBER,
            default={ CONF_NAME: "Request EL" }
        ): number.number_schema(RotatorReqNumber),
        cv.Optional(
            CONF_MODE_SELECT,
            default={ CONF_NAME: "Antenna Mode" }
        ): select.select_schema(RotatorModeSelect),
        cv.Optional(
            CONF_CALIB_SWITCH,
            default={ CONF_NAME: "Calib Enable" }
        ): switch.switch_schema(RotatorCalibSwitch),
        cv.Required(CONF_AZ_FWD_OUTPUT): cv.use_id(output.FloatOutput),
        cv.Required(CONF_AZ_REV_OUTPUT): cv.use_id(output.FloatOutput),
        cv.Required(CONF_EL_FWD_OUTPUT): cv.use_id(output.FloatOutput),
        cv.Required(CONF_EL_REV_OUTPUT): cv.use_id(output.FloatOutput),
        cv.Optional(CONF_REPORT_COUNT, default=5):   cv.uint32_t,
        cv.Optional(CONF_ALPHA,        default=0.1): cv.float_,
        cv.Optional(CONF_CAL_MD,       default=13.10): cv.float_,
        cv.Required(CONF_CAL_ME): CAL_VEC_SCHEMA,
        cv.Required(CONF_CAL_MS): CAL_VEC_SCHEMA,
        cv.Required(CONF_CAL_GE): CAL_VEC_SCHEMA,
        cv.Required(CONF_CAL_GS): CAL_VEC_SCHEMA,
        cv.Optional(CONF_ERROR_MIN,  default=2.0):     cv.float_,
        cv.Optional(CONF_ERROR_MAX,  default=45.0):    cv.float_,
        cv.Optional(CONF_ERROR_GAIN, default=1/45.0):  cv.float_,
        cv.Optional(CONF_MIN_SPEED,  default=.25):     cv.float_,
        cv.Optional(CONF_WIND_MAX,   default=800.0):   cv.float_,
        cv.Optional(CONF_LSM303D_ADDRESS, default=0x1E): cv.one_of(0x1D, 0x1E, int=True),
    }
).extend(cv.polling_component_schema("1s")).extend(i2c.i2c_device_schema(None))


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)

    curAzSensor = await sensor.new_sensor(config[CONF_CUR_AZ_SENSOR])
    cg.add(var.set_curAz_sensor(curAzSensor))

    curElSensor = await sensor.new_sensor(config[CONF_CUR_EL_SENSOR])
    cg.add(var.set_curEl_sensor(curElSensor))

    spdAzSensor = await sensor.new_sensor(config[CONF_SPD_AZ_SENSOR])
    cg.add(var.set_spdAz_sensor(spdAzSensor))

    spdElSensor = await sensor.new_sensor(config[CONF_SPD_EL_SENSOR])
    cg.add(var.set_spdEl_sensor(spdElSensor))

    windAzSensor = await sensor.new_sensor(config[CONF_WIND_AZ_SENSOR])
    cg.add(var.set_windAz_sensor(windAzSensor))

    resetCountSensor = await sensor.new_sensor(config[CONF_RESET_COUNT_SENSOR])
    cg.add(var.set_resetCount_sensor(resetCountSensor))

    validCountSensor = await sensor.new_sensor(config[CONF_VALID_COUNT_SENSOR])
    cg.add(var.set_validCount_sensor(validCountSensor))

    errorCountSensor = await sensor.new_sensor(config[CONF_ERROR_COUNT_SENSOR])
    cg.add(var.set_errorCount_sensor(errorCountSensor))

    calibCountSensor = await sensor.new_sensor(config[CONF_CALIB_COUNT_SENSOR])
    cg.add(var.set_calibCount_sensor(calibCountSensor))

    calibStringSensor = await text_sensor.new_text_sensor(config[CONF_CALIB_STRING_SENSOR])
    cg.add(var.set_calibString_sensor(calibStringSensor))

    azFwdOut = await cg.get_variable(config[CONF_AZ_FWD_OUTPUT])
    cg.add(var.set_az_fwd_output(azFwdOut))

    azRevOut = await cg.get_variable(config[CONF_AZ_REV_OUTPUT])
    cg.add(var.set_az_rev_output(azRevOut))

    elFwdOut = await cg.get_variable(config[CONF_EL_FWD_OUTPUT])
    cg.add(var.set_el_fwd_output(elFwdOut))

    elRevOut = await cg.get_variable(config[CONF_EL_REV_OUTPUT])
    cg.add(var.set_el_rev_output(elRevOut))

    req_az = await number.new_number(config[CONF_REQ_AZ_NUMBER], min_value=-180.0, max_value=180.0, step=0.1)
    cg.add(req_az.set_parent(var))
    cg.add(req_az.set_is_az(True))
    cg.add(var.set_req_az_number(req_az))

    req_el = await number.new_number(config[CONF_REQ_EL_NUMBER], min_value=0.0, max_value=85.0, step=0.1)
    cg.add(req_el.set_parent(var))
    cg.add(req_el.set_is_az(False))
    cg.add(var.set_req_el_number(req_el))

    mode_sel = await select.new_select(config[CONF_MODE_SELECT], options=ANTENNA_MODES)
    cg.add(mode_sel.set_parent(var))
    cg.add(var.set_mode_select(mode_sel))

    calib_sw = await switch.new_switch(config[CONF_CALIB_SWITCH])
    cg.add(calib_sw.set_parent(var))
    cg.add(var.set_calib_switch(calib_sw))

    cg.add(var.set_report_count(config[CONF_REPORT_COUNT]))
    cg.add(var.set_alpha(config[CONF_ALPHA]))
    cg.add(var.set_cal_md(config[CONF_CAL_MD]))

    me = config[CONF_CAL_ME]
    cg.add(var.set_cal_me(me[0], me[1], me[2]))
    ms = config[CONF_CAL_MS]
    cg.add(var.set_cal_ms(ms[0], ms[1], ms[2]))
    ge = config[CONF_CAL_GE]
    cg.add(var.set_cal_ge(ge[0], ge[1], ge[2]))
    gs = config[CONF_CAL_GS]
    cg.add(var.set_cal_gs(gs[0], gs[1], gs[2]))

    cg.add(var.set_error_min(config[CONF_ERROR_MIN]))
    cg.add(var.set_error_max(config[CONF_ERROR_MAX]))
    cg.add(var.set_error_gain(config[CONF_ERROR_GAIN]))
    cg.add(var.set_min_speed(config[CONF_MIN_SPEED]))
    cg.add(var.set_wind_max(config[CONF_WIND_MAX]))
    cg.add(var.set_lsm303d_address(config[CONF_LSM303D_ADDRESS]))
