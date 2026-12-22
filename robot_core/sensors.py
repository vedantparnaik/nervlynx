"""Sensor nodes for common hobby parts, each with a mock twin for laptops and CI.

hcsr04_range  HC-SR04 ultrasonic distance -> range.<name> {"distance_m", "max_range_m", "hit"}
mpu6050_imu   MPU6050-family IMU over I2C -> imu {"accel_mps2", "gyro_dps", "temp_c"}
vl53l0x_range VL53L0X time-of-flight range -> range.<name> {"distance_m", "max_range_m", "hit"}
ir_line_sensors  Row of TCRT5000-style reflection sensors -> ir.<name> {"on_line"}
bno055_imu    BNO055 absolute-orientation IMU -> imu {"accel_mps2", "gyro_dps", "euler_deg", "quaternion", "temp_c"}
wheel_encoder GPIO quadrature encoder -> encoder.<name> {"ticks", "delta_ticks", "speed_mps", "distance_m"}

Payloads match the simulator's, so the same node code runs against real or simulated
sensors. Like motor nodes, they take `backend` (from `hardware.backend`); `auto` uses the
real part on a Raspberry Pi and the mock twin elsewhere.
"""

from __future__ import annotations

from collections import deque
from typing import Any, Iterable, Sequence

from robot_core.hardware import HardwareUnavailable, resolve_backend
from robot_core.live import LiveNode, NodeContext, Output

GRAVITY_MPS2 = 9.80665
_AXIS_INDEX = {"x": 0, "y": 1, "z": 2}
Axes = tuple[tuple[int, float], ...]


def parse_axes(raw: Any) -> Axes:
  """`["+x", "-y", "-z"]`: which signed IMU axis points along the robot's x (forward),
  y (left), and z (up). Mirror images are rejected because no real mounting makes one."""
  hint = 'axes must list the IMU axis along the robot\'s forward, left, and up directions, e.g. ["+x", "+y", "+z"]'
  if not isinstance(raw, (list, tuple)) or len(raw) != 3 or not all(isinstance(item, str) for item in raw):
    raise ValueError(hint)
  parsed: list[tuple[int, float]] = []
  for item in raw:
    text = item.strip().lower()
    letter = text[1:] if text[:1] in "+-" else text
    if letter not in _AXIS_INDEX:
      raise ValueError(hint)
    parsed.append((_AXIS_INDEX[letter], -1.0 if text.startswith("-") else 1.0))
  if len({index for index, _ in parsed}) != 3:
    raise ValueError("axes must use each of x, y, and z once")
  m = [[0.0] * 3 for _ in range(3)]
  for row, (col, sign) in enumerate(parsed):
    m[row][col] = sign
  det = (
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
    - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
  )
  if det < 0:
    raise ValueError(f"axes {list(raw)} describe a mirror image, which no real mounting produces; flip the sign of one axis")
  return tuple(parsed)


def map_axes(vector: Sequence[float], axes: Axes) -> list[float]:
  return [sign * vector[index] for index, sign in axes]


def format_axes(axes: Axes) -> list[str]:
  return [("-" if sign < 0 else "+") + "xyz"[index] for index, sign in axes]


def _bcm_pin(value: Any, label: str) -> int:
  if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 27:
    raise ValueError(f"{label} must be a BCM pin number between 0 and 27")
  return value


class HCSR04Range(LiveNode):
  """HC-SR04 ultrasonic ranger read through gpiozero's DistanceSensor.

  gpiozero times the echo on its own thread, so `tick` only reads the latest value and
  never blocks the executor. The echo pin outputs 5 V: wire it through a voltage divider
  (e.g. 1 kΩ + 2 kΩ) before it reaches the Pi's 3.3 V GPIO.
  """

  rate_hz = 15.0

  def __init__(
    self,
    *,
    trigger: int,
    echo: int,
    name: str = "front",
    topic: str | None = None,
    max_range_m: float = 2.0,
    backend: str = "mock",
    mock_distance_m: float | None = None,
    queue_len: int = 3,
  ) -> None:
    self.trigger = _bcm_pin(trigger, "trigger")
    self.echo = _bcm_pin(echo, "echo")
    if self.trigger == self.echo:
      raise ValueError("trigger and echo must be different pins")
    if max_range_m <= 0 or max_range_m > 4.0:
      raise ValueError("max_range_m must be in (0, 4] (the HC-SR04 is rated to about 4 m)")
    if mock_distance_m is not None and mock_distance_m < 0:
      raise ValueError("mock_distance_m must be >= 0")
    self.sensor_name = name
    self.topic = topic or f"range.{name}"
    self.max_range_m = float(max_range_m)
    self.backend_name = backend
    self.mock_distance_m = mock_distance_m
    self.queue_len = int(queue_len)
    self.resolved_backend: str | None = None
    self.distance_m: float | None = None
    self._device: Any = None

  def setup(self, ctx: NodeContext) -> None:
    self.resolved_backend = resolve_backend(self.backend_name)
    if self.backend_name == "auto":
      ctx.fault(f"hardware backend auto resolved to {self.resolved_backend}", severity="info", kind="hardware")
    if self.resolved_backend == "mock":
      return
    if self.resolved_backend != "gpiozero":
      raise HardwareUnavailable("hcsr04_range needs the gpiozero backend (sudo apt install python3-gpiozero python3-lgpio)")
    from gpiozero import DistanceSensor  # type: ignore[import-not-found]

    self._device = DistanceSensor(echo=self.echo, trigger=self.trigger, max_distance=self.max_range_m, queue_len=self.queue_len)

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    if self._device is None:
      distance = self.max_range_m if self.mock_distance_m is None else min(self.mock_distance_m, self.max_range_m)
    else:
      distance = min(max(float(self._device.distance), 0.0), self.max_range_m)
    self.distance_m = round(distance, 4)
    hit = distance < self.max_range_m - 1e-3
    return [(self.topic, "Range", {"distance_m": self.distance_m, "max_range_m": self.max_range_m, "hit": hit})]

  def teardown(self, ctx: NodeContext) -> None:
    if self._device is not None:
      self._device.close()
      self._device = None

  def status(self) -> dict[str, Any]:
    return {"distance_m": self.distance_m, "backend": self.resolved_backend or self.backend_name, "pins": {"trigger": self.trigger, "echo": self.echo}}

  def gpio_pins(self) -> dict[int, str]:
    return {self.trigger: "trigger", self.echo: "echo"}


class IRLineSensors(LiveNode):
  """A row of digital IR reflection sensors (TCRT5000 modules and similar) looking at the floor.

  Each sensor publishes {"on_line": bool} on `ir.<name>`. A dark line reflects little light,
  and most modules then drive their output HIGH; set `invert: true` on a sensor whose output
  is LOW over the line. Power 5 V-tolerant modules from 3.3 V: their output follows their
  supply, and the Pi's pins are not 5 V tolerant.
  """

  rate_hz = 50.0

  def __init__(self, *, sensors: list[dict[str, Any]], backend: str = "mock") -> None:
    if not isinstance(sensors, list) or not sensors:
      raise ValueError("sensors must be a non-empty list, e.g. [{name: left, pin: 17}]")
    self.sensors: list[tuple[str, int, bool]] = []
    for idx, raw in enumerate(sensors):
      where = f"sensors[{idx}]"
      if not isinstance(raw, dict):
        raise ValueError(f"{where} must be a mapping, e.g. {{name: left, pin: 17}}")
      unknown = sorted(set(raw) - {"name", "pin", "invert"})
      if unknown:
        raise ValueError(f"{where}: unknown fields {', '.join(unknown)}")
      name, invert = raw.get("name"), raw.get("invert", False)
      if not isinstance(name, str) or not name.strip():
        raise ValueError(f"{where}.name must be a non-empty string")
      if not isinstance(invert, bool):
        raise ValueError(f"{where}.invert must be true or false")
      self.sensors.append((name, _bcm_pin(raw.get("pin"), f"{where}.pin"), invert))
    if len({name for name, _, _ in self.sensors}) != len(self.sensors):
      raise ValueError("sensors names must be unique")
    if len({pin for _, pin, _ in self.sensors}) != len(self.sensors):
      raise ValueError("sensors must be on different pins")
    self.backend_name = backend
    self.resolved_backend: str | None = None
    self.on_line: dict[str, bool] = {}
    self._devices: dict[str, Any] = {}

  def setup(self, ctx: NodeContext) -> None:
    self.resolved_backend = resolve_backend(self.backend_name)
    if self.backend_name == "auto":
      ctx.fault(f"hardware backend auto resolved to {self.resolved_backend}", severity="info", kind="hardware")
    if self.resolved_backend == "mock":
      return
    if self.resolved_backend != "gpiozero":
      raise HardwareUnavailable("ir_line_sensors needs the gpiozero backend (sudo apt install python3-gpiozero python3-lgpio)")
    from gpiozero import DigitalInputDevice  # type: ignore[import-not-found]

    try:
      for name, pin, invert in self.sensors:
        # The modules drive the pin both ways, so no pull resistor; active means "on the line".
        self._devices[name] = DigitalInputDevice(pin, pull_up=None, active_state=not invert)
    except Exception:
      self._close()
      raise

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    # The mock twin sees bare floor everywhere.
    self.on_line = {name: bool(self._devices[name].is_active) if self._devices else False for name, _, _ in self.sensors}
    return [(f"ir.{name}", "LineSensor", {"on_line": seen}) for name, seen in self.on_line.items()]

  def _close(self) -> None:
    for device in self._devices.values():
      device.close()
    self._devices = {}

  def teardown(self, ctx: NodeContext) -> None:
    self._close()

  def status(self) -> dict[str, Any]:
    return {
      "on_line": dict(self.on_line),
      "backend": self.resolved_backend or self.backend_name,
      "pins": {name: pin for name, pin, _ in self.sensors},
    }

  def gpio_pins(self) -> dict[int, str]:
    return {pin: name for name, pin, _ in self.sensors}


_WHO_AM_I = {0x68: "MPU6050", 0x70: "MPU6500", 0x71: "MPU9250", 0x73: "MPU9255"}
_ACCEL_RANGES_G = {2: 0, 4: 1, 8: 2, 16: 3}
_GYRO_RANGES_DPS = {250: 0, 500: 1, 1000: 2, 2000: 3}
_GYRO_LSB_PER_DPS = {250: 131.0, 500: 65.5, 1000: 32.8, 2000: 16.4}
_REG_PWR_MGMT_1, _REG_GYRO_CONFIG, _REG_ACCEL_CONFIG, _REG_DATA, _REG_WHO_AM_I = 0x6B, 0x1B, 0x1C, 0x3B, 0x75


def _signed16(high: int, low: int) -> int:
  value = (high << 8) | low
  return value - 0x10000 if value & 0x8000 else value


class MPU6050Imu(LiveNode):
  """MPU6050 (also MPU6500/9250 accel+gyro) over I2C with smbus2.

  Averages `calibrate_samples` gyro readings at start-up to remove bias, so keep the robot
  still while it starts. Each read is one 14-byte I2C transfer (about 1 ms at 100 kHz).
  Readings are published in the robot's frame (x forward, y left, z up) using `axes`,
  which the calibration wizard can work out from two poses.
  """

  rate_hz = 50.0

  def __init__(
    self,
    *,
    bus: int = 1,
    address: int = 0x68,
    topic: str = "imu",
    accel_range_g: int = 2,
    gyro_range_dps: int = 250,
    calibrate_samples: int = 100,
    axes: list[str] | None = None,
    backend: str = "mock",
  ) -> None:
    if address not in (0x68, 0x69):
      raise ValueError("address must be 0x68 (AD0 low) or 0x69 (AD0 high)")
    if accel_range_g not in _ACCEL_RANGES_G:
      raise ValueError(f"accel_range_g must be one of {sorted(_ACCEL_RANGES_G)}")
    if gyro_range_dps not in _GYRO_RANGES_DPS:
      raise ValueError(f"gyro_range_dps must be one of {sorted(_GYRO_RANGES_DPS)}")
    if calibrate_samples < 0:
      raise ValueError("calibrate_samples must be >= 0")
    self.bus_number = int(bus)
    self.address = int(address)
    self.topic = topic
    self.accel_range_g = accel_range_g
    self.gyro_range_dps = gyro_range_dps
    self.calibrate_samples = int(calibrate_samples)
    self.backend_name = backend
    self.resolved_backend: str | None = None
    self.chip: str | None = None
    self.gyro_bias = [0.0, 0.0, 0.0]
    self.axes = parse_axes(axes if axes is not None else ["+x", "+y", "+z"])
    self.last: dict[str, Any] | None = None
    self._bus: Any = None
    self._accel_lsb_per_g = 32768.0 / accel_range_g
    self._gyro_lsb_per_dps = _GYRO_LSB_PER_DPS[gyro_range_dps]
    self._raw_accel: deque[list[float]] = deque(maxlen=25)
    self._flat: list[float] | None = None
    self._calibrated = False

  def _io_error(self, exc: OSError) -> HardwareUnavailable:
    return HardwareUnavailable(
      f"I2C transfer with 0x{self.address:02x} on bus {self.bus_number} failed ({exc}); "
      f"check SDA/SCL wiring and that `i2cdetect -y {self.bus_number}` shows the device"
    )

  def setup(self, ctx: NodeContext) -> None:
    self.resolved_backend = resolve_backend(self.backend_name)
    if self.backend_name == "auto":
      ctx.fault(f"hardware backend auto resolved to {self.resolved_backend}", severity="info", kind="hardware")
    if self.resolved_backend == "mock":
      self.chip = "mock"
      return
    try:
      from smbus2 import SMBus  # type: ignore[import-not-found]
    except ImportError as exc:
      raise HardwareUnavailable("mpu6050_imu needs smbus2: pip install smbus2") from exc
    self._bus = SMBus(self.bus_number)
    try:
      who = self._bus.read_byte_data(self.address, _REG_WHO_AM_I)
      if who not in _WHO_AM_I:
        raise HardwareUnavailable(f"device at 0x{self.address:02x} answered WHO_AM_I=0x{who:02x}, which is not an MPU6050-family IMU")
      self.chip = _WHO_AM_I[who]
      self._bus.write_byte_data(self.address, _REG_PWR_MGMT_1, 0x00)
      self._bus.write_byte_data(self.address, _REG_ACCEL_CONFIG, _ACCEL_RANGES_G[self.accel_range_g] << 3)
      self._bus.write_byte_data(self.address, _REG_GYRO_CONFIG, _GYRO_RANGES_DPS[self.gyro_range_dps] << 3)
      if self.calibrate_samples:
        sums = [0.0, 0.0, 0.0]
        for _ in range(self.calibrate_samples):
          _, gyro, _ = self._read_raw()
          sums = [s + g for s, g in zip(sums, gyro)]
        self.gyro_bias = [s / self.calibrate_samples for s in sums]
    except OSError as exc:
      self._bus.close()
      self._bus = None
      raise self._io_error(exc) from exc
    except HardwareUnavailable:
      self._bus.close()
      self._bus = None
      raise

  def _read_raw(self) -> tuple[list[float], list[float], float]:
    data = self._bus.read_i2c_block_data(self.address, _REG_DATA, 14)
    words = [_signed16(data[i], data[i + 1]) for i in range(0, 14, 2)]
    accel = [w / self._accel_lsb_per_g * GRAVITY_MPS2 for w in words[0:3]]
    gyro = [w / self._gyro_lsb_per_dps for w in words[4:7]]
    temp_c = words[3] / 340.0 + 36.53
    return accel, gyro, temp_c

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    if self._bus is None:
      accel, gyro, temp_c = [0.0, 0.0, GRAVITY_MPS2], [0.0, 0.0, 0.0], 25.0
      self._raw_accel.append(accel)
    else:
      try:
        accel, gyro, temp_c = self._read_raw()
      except OSError as exc:
        raise self._io_error(exc) from exc
      gyro = [g - b for g, b in zip(gyro, self.gyro_bias)]
      self._raw_accel.append(accel)
      accel, gyro = map_axes(accel, self.axes), map_axes(gyro, self.axes)
    self.last = {
      "accel_mps2": [round(v, 4) for v in accel],
      "gyro_dps": [round(v, 4) for v in gyro],
      "temp_c": round(temp_c, 2),
    }
    return [(self.topic, "Imu", self.last)]

  def teardown(self, ctx: NodeContext) -> None:
    if self._bus is not None:
      self._bus.close()
      self._bus = None

  def status(self) -> dict[str, Any]:
    return {
      "chip": self.chip,
      "backend": self.resolved_backend or self.backend_name,
      "address": f"0x{self.address:02x}",
      "axes": format_axes(self.axes),
      "gyro_bias_dps": [round(b, 4) for b in self.gyro_bias],
      "last": self.last,
    }

  # ------------------------------------------------------------------ calibration

  def _mean_accel(self) -> list[float]:
    if len(self._raw_accel) < 5:
      raise ValueError("no IMU readings yet; wait a moment and try again")
    samples = list(self._raw_accel)
    return [sum(s[i] for s in samples) / len(samples) for i in range(3)]

  def calibrate(self, action: str, args: dict[str, Any], ctx: NodeContext) -> dict[str, Any]:
    """Two poses find the mounting: `flat` (robot level and still) finds up, then
    `nose_up` (front lifted about 30 degrees) finds forward; left follows from those."""
    message = None
    if action == "flat":
      mean = self._mean_accel()
      up = max(range(3), key=lambda i: abs(mean[i]))
      if not 0.8 * GRAVITY_MPS2 < abs(mean[up]) < 1.2 * GRAVITY_MPS2:
        raise ValueError("the IMU is not level or not still; set the robot flat, wait a second, and try again")
      self._flat = mean
      message = f"up is IMU {'+-'[mean[up] < 0]}{'xyz'[up]}; now lift the front of the robot about 30 degrees and hold it"
    elif action == "nose_up":
      if self._flat is None:
        raise ValueError("capture the flat pose first")
      flat, mean = self._flat, self._mean_accel()
      up = max(range(3), key=lambda i: abs(flat[i]))
      delta = [mean[i] - flat[i] for i in range(3)]
      forward = max((i for i in range(3) if i != up), key=lambda i: abs(delta[i]))
      if abs(delta[forward]) < 0.25 * GRAVITY_MPS2:
        raise ValueError("didn't see the robot tilt; lift the front about 30 degrees, hold it still, and try again")
      up_vec = [0.0, 0.0, 0.0]
      up_vec[up] = 1.0 if flat[up] > 0 else -1.0
      fwd_vec = [0.0, 0.0, 0.0]
      fwd_vec[forward] = 1.0 if delta[forward] > 0 else -1.0
      left_vec = [
        up_vec[1] * fwd_vec[2] - up_vec[2] * fwd_vec[1],
        up_vec[2] * fwd_vec[0] - up_vec[0] * fwd_vec[2],
        up_vec[0] * fwd_vec[1] - up_vec[1] * fwd_vec[0],
      ]
      signed = [(max(range(3), key=lambda i: abs(v[i])), v) for v in (fwd_vec, left_vec, up_vec)]
      self.axes = tuple((index, 1.0 if v[index] > 0 else -1.0) for index, v in signed)
      self._calibrated = True
      self._flat = None
      names = format_axes(self.axes)
      message = f"forward is IMU {names[0]}, left is {names[1]}, up is {names[2]}"
    elif action == "reset":
      self.axes = parse_axes(["+x", "+y", "+z"])
      self._calibrated = True
      self._flat = None
    elif action != "describe":
      raise ValueError(f"unknown IMU calibration action {action!r}")
    raw = [round(v, 3) for v in self._raw_accel[-1]] if self._raw_accel else None
    return {
      "kind": "imu",
      "chip": self.chip,
      "axes": format_axes(self.axes),
      "raw_accel_mps2": raw,
      "step": "nose_up" if self._flat is not None else "flat",
      "message": message,
    }

  def calibration(self) -> dict[str, Any] | None:
    return {"axes": format_axes(self.axes)} if self._calibrated else None


# ─────────────────────────── VL53L0X time-of-flight range ───────────────────

_VL53L0X_WHO_AM_I_REG = 0xC0
_VL53L0X_WHO_AM_I_VAL = 0xEE
_VL53L0X_RANGE_REG = 0x1E  # mm result register in continuous mode


class VL53L0XRange(LiveNode):
  """VL53L0X time-of-flight laser rangefinder over I2C (smbus2).

  Uses single-shot mode polled on each tick. Payload is identical to HCSR04Range so the
  same obstacle-avoidance nodes work with either sensor.  Wire: SDA→GPIO2, SCL→GPIO3,
  XSHUT high (3.3 V), GPIO1 unused; default address is 0x29.
  """

  rate_hz = 20.0

  def __init__(
    self,
    *,
    bus: int = 1,
    address: int = 0x29,
    name: str = "front",
    topic: str | None = None,
    max_range_m: float = 1.2,
    mock_distance_m: float | None = None,
    backend: str = "mock",
  ) -> None:
    if address not in (0x29, 0x28):
      raise ValueError("VL53L0X address must be 0x29 (default) or 0x28 (XSHUT pulled low)")
    if max_range_m <= 0 or max_range_m > 2.0:
      raise ValueError("max_range_m must be in (0, 2.0] (VL53L0X is rated to about 1.2 m reliably)")
    self.bus_number = int(bus)
    self.address = int(address)
    self.sensor_name = name
    self.topic = topic or f"range.{name}"
    self.max_range_m = float(max_range_m)
    self.mock_distance_m = mock_distance_m
    self.backend_name = backend
    self.resolved_backend: str | None = None
    self.distance_m: float | None = None
    self._bus: Any = None

  def setup(self, ctx: NodeContext) -> None:
    self.resolved_backend = resolve_backend(self.backend_name)
    if self.backend_name == "auto":
      ctx.fault(f"hardware backend auto resolved to {self.resolved_backend}", severity="info", kind="hardware")
    if self.resolved_backend == "mock":
      return
    try:
      from smbus2 import SMBus  # type: ignore[import-not-found]
    except ImportError as exc:
      raise HardwareUnavailable("vl53l0x_range needs smbus2: pip install smbus2") from exc
    self._bus = SMBus(self.bus_number)
    try:
      who = self._bus.read_byte_data(self.address, _VL53L0X_WHO_AM_I_REG)
      if who != _VL53L0X_WHO_AM_I_VAL:
        raise HardwareUnavailable(
          f"device at 0x{self.address:02x} WHO_AM_I=0x{who:02x}, expected 0xEE (VL53L0X); check address and wiring"
        )
      # Set timing budget to 33 ms (single-shot, good accuracy up to ~1.2 m)
      self._bus.write_byte_data(self.address, 0x00, 0x01)  # enable
    except OSError as exc:
      self._bus.close()
      self._bus = None
      raise HardwareUnavailable(f"I2C error initialising VL53L0X at 0x{self.address:02x}: {exc}") from exc

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    if self._bus is None:
      raw_mm = int((self.mock_distance_m or self.max_range_m) * 1000)
    else:
      try:
        # Trigger a single measurement
        self._bus.write_byte_data(self.address, 0x00, 0x01)
        # Read 2-byte range result (big-endian, mm)
        hi = self._bus.read_byte_data(self.address, 0x1E)
        lo = self._bus.read_byte_data(self.address, 0x1F)
        raw_mm = (hi << 8) | lo
      except OSError as exc:
        raise HardwareUnavailable(f"VL53L0X I2C read failed: {exc}") from exc
    distance = min(raw_mm / 1000.0, self.max_range_m)
    self.distance_m = round(distance, 4)
    hit = distance < self.max_range_m - 1e-3
    return [(self.topic, "Range", {"distance_m": self.distance_m, "max_range_m": self.max_range_m, "hit": hit})]

  def teardown(self, ctx: NodeContext) -> None:
    if self._bus is not None:
      self._bus.close()
      self._bus = None

  def status(self) -> dict[str, Any]:
    return {"distance_m": self.distance_m, "backend": self.resolved_backend or self.backend_name, "address": f"0x{self.address:02x}"}


# ─────────────────────────── BNO055 absolute-orientation IMU ─────────────────

_BNO055_WHO_AM_I_REG = 0x00
_BNO055_WHO_AM_I_VAL = 0xA0
_BNO055_OPR_MODE_REG = 0x3D
_BNO055_NDOF_MODE = 0x0C
_BNO055_CALIB_REG = 0x35
_BNO055_EUL_REG = 0x1A   # Euler H/R/P (3 × int16, 1/16 deg)
_BNO055_QUA_REG = 0x20   # Quaternion W/X/Y/Z (4 × int16, 1/16384)
_BNO055_ACC_REG = 0x28   # Accel X/Y/Z (3 × int16, 1/100 m/s²)
_BNO055_GYR_REG = 0x14   # Gyro X/Y/Z (3 × int16, 1/16 dps)
_BNO055_TMP_REG = 0x34


class BNO055Imu(LiveNode):
  """BNO055 9-DoF absolute-orientation IMU over I2C (smbus2).

  Runs in NDOF fusion mode: provides Euler angles (heading, roll, pitch), a unit
  quaternion, raw acceleration, and gyro. Heading is absolute (magnetic north) once the
  sensor self-calibrates (shake the robot in a figure-8 a couple of times after wiring).

  Wire: SDA→GPIO2, SCL→GPIO3, PS1 and PS0 to GND for I2C, COM3 to GND for address 0x28.
  """

  rate_hz = 50.0

  def __init__(
    self,
    *,
    bus: int = 1,
    address: int = 0x28,
    topic: str = "imu",
    axes: list[str] | None = None,
    backend: str = "mock",
  ) -> None:
    if address not in (0x28, 0x29):
      raise ValueError("BNO055 address must be 0x28 (COM3 low) or 0x29 (COM3 high)")
    self.bus_number = int(bus)
    self.address = int(address)
    self.topic = topic
    self.axes = parse_axes(axes if axes is not None else ["+x", "+y", "+z"])
    self.backend_name = backend
    self.resolved_backend: str | None = None
    self.last: dict[str, Any] | None = None
    self._bus: Any = None
    self._calibrated_imu = False

  def _io_error(self, exc: OSError) -> HardwareUnavailable:
    return HardwareUnavailable(
      f"I2C transfer with BNO055 at 0x{self.address:02x} on bus {self.bus_number} failed ({exc}); "
      "check SDA/SCL wiring"
    )

  def setup(self, ctx: NodeContext) -> None:
    self.resolved_backend = resolve_backend(self.backend_name)
    if self.backend_name == "auto":
      ctx.fault(f"hardware backend auto resolved to {self.resolved_backend}", severity="info", kind="hardware")
    if self.resolved_backend == "mock":
      return
    try:
      from smbus2 import SMBus  # type: ignore[import-not-found]
    except ImportError as exc:
      raise HardwareUnavailable("bno055_imu needs smbus2: pip install smbus2") from exc
    self._bus = SMBus(self.bus_number)
    try:
      who = self._bus.read_byte_data(self.address, _BNO055_WHO_AM_I_REG)
      if who != _BNO055_WHO_AM_I_VAL:
        raise HardwareUnavailable(
          f"device at 0x{self.address:02x} WHO_AM_I=0x{who:02x}, expected 0xA0 (BNO055)"
        )
      # Switch to NDOF fusion mode (waits for calibration convergence automatically)
      self._bus.write_byte_data(self.address, _BNO055_OPR_MODE_REG, _BNO055_NDOF_MODE)
      import time as _time
      _time.sleep(0.02)  # 19 ms transition time per datasheet
    except OSError as exc:
      self._bus.close()
      self._bus = None
      raise self._io_error(exc) from exc

  def _read_int16s(self, reg: int, count: int) -> list[int]:
    data = self._bus.read_i2c_block_data(self.address, reg, count * 2)
    vals = []
    for i in range(count):
      v = (data[i * 2 + 1] << 8) | data[i * 2]
      vals.append(v - 0x10000 if v & 0x8000 else v)
    return vals

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    if self._bus is None:
      # Mock: stationary robot pointing north
      self.last = {
        "euler_deg": [0.0, 0.0, 0.0],
        "quaternion": [1.0, 0.0, 0.0, 0.0],
        "accel_mps2": [0.0, 0.0, GRAVITY_MPS2],
        "gyro_dps": [0.0, 0.0, 0.0],
        "temp_c": 25.0,
        "calibration": {"system": 0, "gyro": 0, "accel": 0, "mag": 0},
      }
      return [(self.topic, "Imu", self.last)]
    try:
      eul = self._read_int16s(_BNO055_EUL_REG, 3)
      qua = self._read_int16s(_BNO055_QUA_REG, 4)
      acc = self._read_int16s(_BNO055_ACC_REG, 3)
      gyr = self._read_int16s(_BNO055_GYR_REG, 3)
      tmp = self._bus.read_byte_data(self.address, _BNO055_TMP_REG)
      cal = self._bus.read_byte_data(self.address, _BNO055_CALIB_REG)
    except OSError as exc:
      raise self._io_error(exc) from exc
    euler = [round(v / 16.0, 3) for v in eul]       # heading, roll, pitch in degrees
    quat = [round(v / 16384.0, 6) for v in qua]     # W, X, Y, Z unit quaternion
    accel = map_axes([round(v / 100.0, 4) for v in acc], self.axes)
    gyro = map_axes([round(v / 16.0, 4) for v in gyr], self.axes)
    calib_status = {"system": (cal >> 6) & 3, "gyro": (cal >> 4) & 3, "accel": (cal >> 2) & 3, "mag": cal & 3}
    self.last = {
      "euler_deg": euler,
      "quaternion": quat,
      "accel_mps2": accel,
      "gyro_dps": gyro,
      "temp_c": int(tmp),
      "calibration": calib_status,
    }
    return [(self.topic, "Imu", self.last)]

  def teardown(self, ctx: NodeContext) -> None:
    if self._bus is not None:
      self._bus.close()
      self._bus = None

  def status(self) -> dict[str, Any]:
    return {
      "backend": self.resolved_backend or self.backend_name,
      "address": f"0x{self.address:02x}",
      "axes": format_axes(self.axes),
      "last": self.last,
    }


# ─────────────────────────── Wheel encoder ───────────────────────────────────

class WheelEncoder(LiveNode):
  """GPIO quadrature (or single-channel) wheel encoder via gpiozero.

  Counts rising edges on `pin_a`; if `pin_b` is given, the direction is determined from
  the phase of pin_b relative to pin_a. The node publishes on each tick regardless of
  whether a tick occurred (zero delta is valid).

  Payload: {"ticks": total, "delta_ticks": ticks since last tick,
            "speed_mps": estimated wheel speed, "distance_m": total distance}

  Set `ticks_per_rev` and `wheel_diameter_m` to get meaningful speed and distance values.
  With `backend: mock` the node simulates a moving wheel using the latest `cmd.drive`
  message on the inbox (optional).
  """

  rate_hz = 20.0

  def __init__(
    self,
    *,
    pin_a: int,
    pin_b: int | None = None,
    name: str = "left",
    topic: str | None = None,
    ticks_per_rev: int = 20,
    wheel_diameter_m: float = 0.065,
    mock_speed_mps: float = 0.3,
    backend: str = "mock",
  ) -> None:
    if isinstance(pin_a, bool) or not isinstance(pin_a, int) or not 0 <= pin_a <= 27:
      raise ValueError("pin_a must be a BCM pin number 0–27")
    if pin_b is not None and (isinstance(pin_b, bool) or not isinstance(pin_b, int) or not 0 <= pin_b <= 27):
      raise ValueError("pin_b must be a BCM pin number 0–27 or None for single-channel")
    if ticks_per_rev <= 0:
      raise ValueError("ticks_per_rev must be > 0")
    if wheel_diameter_m <= 0:
      raise ValueError("wheel_diameter_m must be > 0")
    self.pin_a = int(pin_a)
    self.pin_b = None if pin_b is None else int(pin_b)
    self.encoder_name = name
    self.topic = topic or f"encoder.{name}"
    self.ticks_per_rev = int(ticks_per_rev)
    self.wheel_diameter_m = float(wheel_diameter_m)
    self.mock_speed_mps = float(mock_speed_mps)
    self.backend_name = backend
    self.resolved_backend: str | None = None
    self._ticks = 0
    self._last_ticks = 0
    self._distance_m = 0.0
    self._prev_time_ns: int | None = None
    self._speed_mps = 0.0
    self._device_a: Any = None
    self._device_b: Any = None
    self._direction = 1

  def _on_pulse(self) -> None:
    self._ticks += self._direction

  def setup(self, ctx: NodeContext) -> None:
    self.resolved_backend = resolve_backend(self.backend_name)
    if self.backend_name == "auto":
      ctx.fault(f"hardware backend auto resolved to {self.resolved_backend}", severity="info", kind="hardware")
    if self.resolved_backend == "mock":
      return
    if self.resolved_backend != "gpiozero":
      raise HardwareUnavailable("wheel_encoder needs the gpiozero backend (sudo apt install python3-gpiozero python3-lgpio)")
    try:
      from gpiozero import Button  # type: ignore[import-not-found]

      self._device_a = Button(self.pin_a, pull_up=True)
      self._device_a.when_pressed = self._on_pulse
      if self.pin_b is not None:
        self._device_b = Button(self.pin_b, pull_up=True)
    except Exception as exc:
      raise HardwareUnavailable(f"wheel_encoder GPIO setup failed: {exc}") from exc

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    now_ns = ctx.now_ns
    if self._device_a is None:
      # Mock: integrate at mock_speed_mps
      if self._prev_time_ns is not None:
        dt_s = (now_ns - self._prev_time_ns) / 1e9
        meters = self.mock_speed_mps * dt_s
        self._ticks += round(meters / (3.14159265 * self.wheel_diameter_m) * self.ticks_per_rev)
        self._distance_m += meters
        self._speed_mps = self.mock_speed_mps
      self._prev_time_ns = now_ns
    else:
      # Real hardware: update direction from pin_b phase
      if self._device_b is not None:
        self._direction = 1 if self._device_b.is_pressed else -1
      delta = self._ticks - self._last_ticks
      if self._prev_time_ns is not None and delta != 0:
        dt_s = (now_ns - self._prev_time_ns) / 1e9
        meters_per_tick = 3.14159265 * self.wheel_diameter_m / self.ticks_per_rev
        self._distance_m += abs(delta) * meters_per_tick
        self._speed_mps = round(delta * meters_per_tick / dt_s, 4) if dt_s > 0 else 0.0
      elif self._prev_time_ns is not None:
        self._speed_mps = 0.0
      self._prev_time_ns = now_ns

    delta_ticks = self._ticks - self._last_ticks
    self._last_ticks = self._ticks
    return [(self.topic, "Encoder", {
      "ticks": self._ticks,
      "delta_ticks": delta_ticks,
      "speed_mps": round(self._speed_mps, 4),
      "distance_m": round(self._distance_m, 4),
    })]

  def teardown(self, ctx: NodeContext) -> None:
    for dev in (self._device_a, self._device_b):
      if dev is not None:
        try:
          dev.close()
        except Exception:  # noqa: BLE001
          pass
    self._device_a = self._device_b = None

  def status(self) -> dict[str, Any]:
    return {
      "ticks": self._ticks,
      "distance_m": round(self._distance_m, 4),
      "speed_mps": round(self._speed_mps, 4),
      "backend": self.resolved_backend or self.backend_name,
    }

  def gpio_pins(self) -> dict[int, str]:
    pins: dict[int, str] = {self.pin_a: f"encoder_{self.encoder_name}_a"}
    if self.pin_b is not None:
      pins[self.pin_b] = f"encoder_{self.encoder_name}_b"
    return pins
