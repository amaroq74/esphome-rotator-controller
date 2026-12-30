# ESPHome Rotator Controller

ESPHome external components for an azimuth/elevation antenna rotator, with a
hamlib-compatible network interface so tracking software such as Gpredict or
`rotctl` can drive it.

| Component | Purpose |
|-----------|---------|
| `rotator_controller` | Reads antenna pointing from an LSM303D accelerometer/magnetometer mounted on the boom and drives the azimuth and elevation motors through four PWM outputs. |
| `hamlib_rotator_server` | TCP server speaking a subset of the hamlib `rotctld` protocol. Requires `rotator_controller`. |

The sensor, calibration, filter and vector code (`lsm`, `cal`, `fil`, `vec`) is
derived from the [SARCNet](http://www.sarcnet.org) rotator project by
Julie VK3FOWL and Joe VK3YSP.

These components run my [satellite tracker antenna rotator](https://n6amq.com/sat-tracker/).
That page has the full build instructions. I drive it from Home Assistant with my
[satellite tracking integration](https://n6amq.com/sat-software/).

## Installation

```yaml
external_components:
  - source: github://amaroq74/esphome-rotator-controller@main
    components: [rotator_controller, hamlib_rotator_server]
```

The controller uses the Arduino framework (`Wire` library) and has been run on
an ESP32 (`esp32dev`).

## rotator_controller

```yaml
i2c:
  id: bus_a
  sda: GPIO21
  scl: GPIO22

output:
  - { platform: ledc, pin: 17, id: az_fwd }
  - { platform: ledc, pin: 16, id: az_rev }
  - { platform: ledc, pin: 19, id: el_fwd }
  - { platform: ledc, pin: 18, id: el_rev }

rotator_controller:
  id: rot_control
  i2c_id: bus_a
  address: 0
  lsm303d_address: 0x1D
  update_interval: 0.1s
  az_fwd_output: az_fwd
  az_rev_output: az_rev
  el_fwd_output: el_fwd
  el_rev_output: el_rev
  cal_me: [0, 0, 0]
  cal_ms: [1, 1, 1]
  cal_ge: [0, 0, 0]
  cal_gs: [1, 1, 1]
```

### Configuration

| Option | Default | Description |
|--------|---------|-------------|
| `az_fwd_output`, `az_rev_output` | required | Float outputs driving the azimuth motor in each direction. |
| `el_fwd_output`, `el_rev_output` | required | Float outputs driving the elevation motor in each direction. |
| `cal_me`, `cal_ms` | required | Magnetometer offset and scale, three values each. |
| `cal_ge`, `cal_gs` | required | Accelerometer offset and scale, three values each. |
| `cal_md` | `13.10` | Magnetic declination in degrees. |
| `lsm303d_address` | `0x1E` | Sensor I2C address, `0x1D` or `0x1E`. |
| `update_interval` | `1s` | Control loop period. |
| `report_count` | `5` | Publish entity states every N control loops. |
| `alpha` | `0.1` | Low-pass filter coefficient for the sensor readings. |
| `error_min` | `2.0` | Pointing error in degrees below which the motor stops. |
| `error_max` | `45.0` | Pointing error in degrees at which the motor runs at full speed. |
| `error_gain` | `1/45` | Gain from pointing error to motor speed. |
| `min_speed` | `0.25` | Minimum output level applied while moving. |
| `wind_max` | `800` | Accumulated azimuth rotation in degrees that triggers an unwind. |
| `field_min`, `field_max` | `0.6`, `1.5` | Calibrated magnetic field strength accepted as healthy. Not used with `az_encoder`. |
| `az_encoder` | none | Take the azimuth from an AS5600 encoder. See [Azimuth encoder](#azimuth-encoder). |

### Entities

Each entity can be renamed or configured with the option shown.

| Option | Type | Default name |
|--------|------|--------------|
| `cur_az_sensor`, `cur_el_sensor` | sensor | Current AZ, Current EL |
| `spd_az_sensor`, `spd_el_sensor` | sensor | Speed AZ, Speed EL |
| `wind_az_sensor` | sensor | Wind AZ |
| `reset_count_sensor`, `valid_count_sensor`, `error_count_sensor`, `calib_count_sensor` | sensor | Reset / Valid / Error / Calib Count |
| `calib_string_sensor` | text sensor | Calib String |
| `req_az_number` (-180 to 180), `req_el_number` (0 to 85) | number | Request AZ, Request EL |
| `mode_select` | select | Antenna Mode |
| `fault_sensor` | binary sensor | Fault |
| `fault_reason_sensor` | text sensor | Fault Reason |
| `reset_fault_button` | button | Reset Fault |
| `wind_verified_sensor` | binary sensor | Wind Verified |
| `sensor_check_sensor` | text sensor | Sensor Check (`OK`, or the LSM303D settings that no longer read back as written, in hex) |
| `mag_field_sensor`, `mag_dip_sensor` | sensor | Mag Field, Mag Dip |
| `mag_x_sensor`, `mag_y_sensor`, `mag_z_sensor` | sensor | Mag X, Mag Y, Mag Z (raw readings) |
| `calib_switch` | switch | Calib Enable |

### Azimuth encoder

An AS5600 magnetic encoder on the azimuth shaft can replace the magnetometer.
The azimuth and wind count then come from the encoder, and only the elevation
from the LSM303D. Without `az_encoder` nothing changes.

```yaml
i2c:
  - { id: bus_a, sda: GPIO21, scl: GPIO22 }
  - { id: bus_enc, sda: GPIO25, scl: GPIO26 }

rotator_controller:
  # ...as above, with i2c_id: bus_a
  az_encoder:
    i2c_id: bus_enc
    offset: 0.0
    reversed: false
```

| Option | Default | Description |
|--------|---------|-------------|
| `i2c_id`, `address` | `0x36` | The encoder's I2C bus and address. |
| `offset` | `0.0` | Degrees added to the encoder angle to give the true azimuth. |
| `reversed` | `false` | Set if the encoder angle falls when the antenna turns clockwise. |
| `angle_sensor` | Encoder Angle | The chip's own angle, 0 to 360, before `offset` and `reversed`. |
| `gain_sensor` | Encoder Gain | The chip's gain. At 3.3 V it runs from 0 to 128, and near 64 is best. |
| `status_sensor` | Encoder Status | `OK`, `No answer`, `No magnet`, `Magnet weak` or `Magnet strong`. |
| `error_count_sensor` | Encoder Error Count | Failed readings since the start. |
| `mag_az_sensor` | Mag AZ | The magnetometer's azimuth, for comparison only. |

Tie the board's DIR pin to ground. To set it up, turn the antenna clockwise by
hand and check that Encoder Angle rises, or set `reversed`. Then point the
antenna at a known azimuth and set `offset` to that azimuth minus Encoder Angle
(plus Encoder Angle if `reversed`).

The encoder measures one turn, and the controller counts whole turns. It loses
count if the antenna moves more than half a turn while the power is off, so
check the cable after that. Changing to an encoder, or changing `offset` or
`reversed`, leaves the wind count unverified until `ResetWind`.

### Modes

| Mode | Behaviour |
|------|-----------|
| `Stopped` | Motors off. |
| `Network` | Track the position commanded by the hamlib server. |
| `Manual` | Track the Request AZ / Request EL numbers. |
| `Park` | Unwind the azimuth, move to 45 degrees elevation, then stop. |
| `Unwind` | Unwind the accumulated azimuth rotation. Entered automatically while tracking when `wind_max` is exceeded and the elevation is below 5 degrees. |
| `Raise`, `Lower`, `RotateCW`, `RotateCCW` | Jog one axis. |
| `ResetWind` | Reset the accumulated azimuth rotation to the current azimuth, and mark it verified. |
| `Fault` | A protection tripped. Shown only; it cannot be selected. |

### Protection

There are no limit switches, so the controller checks the
sensor and the motors against each other and stops when they disagree.

| Fault Reason | Trips when |
|--------------|------------|
| `Azimuth sensor` | The azimuth changes faster than 25 degrees per second, the magnetic field strength is out of range, or a sensor stops answering, for more than 5 seconds. With an encoder this means either sensor, or no magnet, and the field strength is ignored. The motors stop at once, and shorter dropouts resume by themselves. |
| `Azimuth stall` | Less than 3 degrees of travel in 8 seconds at full drive, or 16 seconds at low drive. |
| `Azimuth wrong way` | Travel falls 150 degrees behind what the motor should have done, or a stall ends more than 10 degrees the wrong way. |
| `Elevation stall` | Less than 0.5 degrees of travel in 5 seconds at full drive, or 20 seconds at low drive. |
| `Unwind limit` | An unwind or park takes too long, or increases the wind by more than 45 degrees. |

A fault stops both motors and stays latched, through a restart too, until
**Reset Fault** is pressed. The limits are in
[`rotator_core.h`](components/rotator_controller/rotator_core.h).

After an azimuth fault, on the first boot, and after calibration the wind count
is not verified. `Network`, `Manual`, `Park` and `Unwind` are then refused. Check
the cable, jog it straight with `RotateCW` or `RotateCCW`, then select
`ResetWind`. Each jog stops after 70 seconds, about one turn, until then. If the
azimuth reading is still bad nothing else limits it, so watch the cable.

The motors also stop when a firmware upload starts. The wind count is saved to
flash and survives a restart.

### Calibration

Each sensor board needs its own `cal_*` values. Flash
[`examples/rotor-calibrate.yaml`](examples/rotor-calibrate.yaml), turn on the
**Calib Enable** switch, and move the sensor through all orientations. The
**Calib String** text sensor reports the accumulated calibration values to copy
into your configuration.

## hamlib_rotator_server

```yaml
hamlib_rotator_server:
  rotator_id: rot_control
  server_port: 4533
```

| Option | Default | Description |
|--------|---------|-------------|
| `rotator_id` | required | ID of the `rotator_controller` to drive. |
| `server_port` | `4533` | TCP port to listen on. |
| `net_az_sensor`, `net_el_sensor` | Network AZ, Network EL | Sensors showing the last commanded position. |
| `state_sensor` | Network State | Connectivity binary sensor, on while a client is commanding the rotator. |

Supported commands: `P <az> <el>` (set position), `p` (get position), and
`S`, `K`, `q` (stop, park, quit), each of which releases network control. One
client is served at a time; a new connection replaces the previous one.
While a fault is latched or the wind count is not verified, `P` is refused with
`RPRT -9`; `p` returns the last trusted position. Commanded azimuth is clamped to -180..180 and elevation to 0..85.

Point Gpredict or `rotctl -m 2 -r <device-ip>:4533` at the device.

## Examples

- [`examples/rotor-control.yaml`](examples/rotor-control.yaml): complete controller with the network server.
- [`examples/rotor-control-encoder.yaml`](examples/rotor-control-encoder.yaml): the same with an AS5600 azimuth encoder.
- [`examples/rotor-calibrate.yaml`](examples/rotor-calibrate.yaml): sensor calibration without the network server.
- [`examples/secrets.yaml.example`](examples/secrets.yaml.example): the secrets the examples expect.

## Tests

The control logic in `rotator_core` has no ESPHome dependency. `tests/run.sh`
builds and tests it on a PC with `g++`, including a replay of two recorded cable
wraps.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE). The SARCNet-derived files retain
their original copyright notices.
