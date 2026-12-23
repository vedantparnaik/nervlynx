"""`opencr`: a TurtleBot3 base, through the ROBOTIS OpenCR board on USB.

Talks to the TurtleBot3 firmware ROBOTIS ships on the board, so nothing needs reflashing.
The board answers register reads and writes in Dynamixel Protocol 2.0 at 1 Mbaud, and does
its own wheel speed control. The register addresses are the ones ROBOTIS's own
`turtlebot3_node` uses.

  cmd.drive {"linear": -1..1, "angular": -1..1}   fractions of max_linear_mps, max_angular_rps
  -> opencr.encoders {"left_ticks", "right_ticks"}, 4096 per wheel turn (for `wheel_odometry`)
  -> imu {"accel_mps2", "gyro_dps", "quaternion" (w, x, y, z)}
  -> battery {"voltage_v", "percent"}

One background thread owns the port, because every register access waits for an answer.
It sends zero velocity when commands go stale, when the e-stop is on, and when the executor
stops ticking, and only sends the board its heartbeat while the executor is ticking.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from typing import Any, Callable, Iterable

from robot_core.hardware import HardwareUnavailable, resolve_backend
from robot_core.live import LiveNode, NodeContext, Output
from robot_core.runtime import RuntimeMessage

_HEADER = b"\xff\xff\xfd\x00"
_READ, _WRITE, _STATUS = 0x02, 0x03, 0x55
_OPENCR_USB_IDS = ("0483:5740",)

# Register addresses in the TurtleBot3 firmware.
HEARTBEAT = 19
IMU_RECALIBRATE = 59
CMD_VELOCITY = 150  # six int32: linear x, y, z then angular x, y, z, in hundredths
STATE = 10  # one block from the clock to the motor-power flag
STATE_LENGTH = 140
DEVICE_STATUS, BATTERY, GYRO, ACCEL, ORIENTATION, POSITION = 18, 42, 60, 72, 96, 136


def _crc_table() -> list[int]:
  table = []
  for byte in range(256):
    crc = byte << 8
    for _ in range(8):
      crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    table.append(crc)
  return table


_CRC = _crc_table()


def crc16(data: bytes) -> int:
  crc = 0
  for byte in data:
    crc = ((crc << 8) & 0xFFFF) ^ _CRC[(crc >> 8) ^ byte]
  return crc


def packet(device_id: int, instruction: int, params: bytes = b"") -> bytes:
  """One Protocol 2.0 packet. FF FF FD inside the body gets an extra FD, so it can't look like a header."""
  body = (bytes((instruction,)) + params).replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")
  head = _HEADER + bytes((device_id,)) + (len(body) + 2).to_bytes(2, "little")
  return head + body + crc16(head + body).to_bytes(2, "little")


class PacketParser:
  """Bytes in, whole valid packets out as (id, instruction, params)."""

  def __init__(self) -> None:
    self._buffer = bytearray()
    self.bad_packets = 0

  def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
    buf = self._buffer
    buf += data
    packets = []
    while True:
      start = buf.find(_HEADER)
      if start < 0:
        del buf[: max(0, len(buf) - 3)]
        break
      del buf[:start]
      if len(buf) < 7:
        break
      length = int.from_bytes(buf[5:7], "little")
      if not 3 <= length <= 1024:
        self.bad_packets += 1
        del buf[:4]
        continue
      if len(buf) < 7 + length:
        break
      raw = bytes(buf[: 7 + length])
      if crc16(raw[:-2]) != int.from_bytes(raw[-2:], "little"):
        self.bad_packets += 1
        del buf[:4]
        continue
      del buf[: 7 + length]
      body = raw[7:-2].replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd")
      packets.append((raw[4], body[0], body[1:]))
    return packets


class SimulatedOpenCR:
  """The board's side of the protocol, for laptops, tests, and the study's emulated robot.

  Same `write` / `read` calls as pyserial. `advance(seconds)` turns the wheels at the
  commanded speed; without it they turn a little for every state read (one twentieth of a second).
  """

  def __init__(self, device_id: int = 200, *, wheel_radius_m: float = 0.033, track_width_m: float = 0.16, auto_advance: bool = True) -> None:
    self.device_id = device_id
    self.registers = bytearray(256)
    struct.pack_into("<h", self.registers, 0, 0x5000)
    self.wheel_radius_m = wheel_radius_m
    self.track_width_m = track_width_m
    self.auto_advance = auto_advance
    self.wheel_turns = [0.0, 0.0]
    self.heading_rad = 0.0
    self.on_command: Callable[[float, float], None] | None = None
    self.heartbeats = 0
    self.closed = False
    self.silent = False
    self._parser = PacketParser()
    self._tx = bytearray()
    struct.pack_into("<ii", self.registers, BATTERY, 1190, 9700)
    struct.pack_into("<f", self.registers, ACCEL + 8, 9.81)
    struct.pack_into("<f", self.registers, ORIENTATION, 1.0)

  @property
  def velocity(self) -> tuple[float, float]:
    values = struct.unpack_from("<6i", self.registers, CMD_VELOCITY)
    return values[0] / 100.0, values[5] / 100.0

  def advance(self, seconds: float) -> None:
    linear, angular = self.velocity
    for side, sign in ((0, -1.0), (1, 1.0)):
      speed = linear + sign * angular * self.track_width_m / 2.0
      self.wheel_turns[side] += speed * seconds / (2.0 * math.pi * self.wheel_radius_m)
    self.heading_rad += angular * seconds
    struct.pack_into("<2i", self.registers, POSITION, *(int(t * 4096) for t in self.wheel_turns))
    struct.pack_into("<f", self.registers, GYRO + 8, angular)
    struct.pack_into("<4f", self.registers, ORIENTATION, math.cos(self.heading_rad / 2), 0.0, 0.0, math.sin(self.heading_rad / 2))

  def write(self, data: bytes) -> int:
    for device_id, instruction, params in self._parser.feed(data):
      if device_id != self.device_id or self.silent:
        continue
      address = int.from_bytes(params[:2], "little")
      reply = b""
      if instruction == _READ:
        length = int.from_bytes(params[2:4], "little")
        if self.auto_advance and address == STATE:
          self.advance(0.05)
        reply = bytes(self.registers[address : address + length])
      elif instruction == _WRITE:
        self.registers[address : address + len(params) - 2] = params[2:]
        if address == HEARTBEAT:
          self.heartbeats += 1
        elif address == CMD_VELOCITY and self.on_command is not None:
          self.on_command(*self.velocity)
      self._tx += packet(self.device_id, _STATUS, b"\x00" + reply)
    return len(data)

  def read(self, size: int = 1) -> bytes:
    data = bytes(self._tx[:size])
    del self._tx[:size]
    return data

  @property
  def in_waiting(self) -> int:
    return len(self._tx)

  def close(self) -> None:
    self.closed = True


class OpenCRBus:
  """Register reads and writes, one at a time, each waiting for the board's answer."""

  def __init__(self, port: Any, device_id: int = 200, timeout_s: float = 0.1) -> None:
    self._port = port
    self._id = device_id
    self._timeout_s = timeout_s
    self._parser = PacketParser()
    self.errors = 0

  def _transact(self, instruction: int, params: bytes, reply_length: int) -> bytes | None:
    self._port.write(packet(self._id, instruction, params))
    deadline = time.monotonic() + self._timeout_s
    while True:
      data = self._port.read(max(1, self._port.in_waiting))
      for device_id, kind, body in self._parser.feed(data) if data else ():
        # A late answer to an earlier request has the wrong length; keep waiting for ours.
        if device_id == self._id and kind == _STATUS and len(body) == reply_length + 1:
          if body[0] & 0x7F:
            self.errors += 1
            return None
          return body[1:]
      if time.monotonic() >= deadline:
        self.errors += 1
        return None

  def read(self, address: int, length: int) -> bytes | None:
    return self._transact(_READ, address.to_bytes(2, "little") + length.to_bytes(2, "little"), length)

  def write(self, address: int, data: bytes) -> bool:
    return self._transact(_WRITE, address.to_bytes(2, "little") + data, 0) is not None


def decode_state(block: bytes) -> dict[str, Any]:
  """The STATE register block as sensor readings."""

  def at(fmt: str, address: int) -> tuple[Any, ...]:
    return struct.unpack_from("<" + fmt, block, address - STATE)

  left, right = at("2i", POSITION)
  volts, percent = at("2i", BATTERY)
  return {
    "device_status": at("b", DEVICE_STATUS)[0],
    "encoders": {"left_ticks": left, "right_ticks": right},
    "imu": {
      "accel_mps2": [round(v, 4) for v in at("3f", ACCEL)],
      "gyro_dps": [round(math.degrees(v), 4) for v in at("3f", GYRO)],
      "quaternion": [round(v, 5) for v in at("4f", ORIENTATION)],
    },
    "battery": {"voltage_v": round(volts / 100.0, 2), "percent": round(percent / 100.0, 1)},
  }


def _open_serial(port: str, baud: int) -> Any:
  try:
    import serial  # type: ignore[import-not-found]
  except ImportError as exc:
    raise HardwareUnavailable("opencr needs pyserial: pip install pyserial (or sudo apt install python3-serial)") from exc
  return serial.Serial(port, baud, timeout=0.02, write_timeout=0.5)


def find_opencr_port(ports: Iterable[tuple[str, str | None]]) -> str:
  candidates = [path for path, usb_id in ports if usb_id in _OPENCR_USB_IDS]
  if len(candidates) == 1:
    return candidates[0]
  if not candidates:
    raise HardwareUnavailable("no OpenCR board found on USB; plug it in and power it, or set port: /dev/ttyACM0")
  raise HardwareUnavailable(f"several boards could be the OpenCR ({', '.join(candidates)}); set port: to the right one")


class OpenCR(LiveNode):
  """Drives a TurtleBot3 base and publishes its encoders, IMU, and battery."""

  rate_hz = 50.0

  def __init__(
    self,
    *,
    port: str = "auto",
    baud: int = 1_000_000,
    device_id: int = 200,
    command_topic: str = "cmd.drive",
    encoder_topic: str = "opencr.encoders",
    imu_topic: str = "imu",
    battery_topic: str = "battery",
    max_linear_mps: float = 0.22,
    max_angular_rps: float = 2.84,
    deadman_s: float = 0.3,
    state_hz: float = 20.0,
    link_timeout_s: float = 1.0,
    calibrate_gyro: bool = True,
    backend: str = "mock",
    open_serial: Callable[[str, int], Any] | None = None,
  ) -> None:
    if deadman_s <= 0 or link_timeout_s <= 0 or not 0 < state_hz <= 100:
      raise ValueError("deadman_s and link_timeout_s must be > 0, and state_hz in (0, 100]")
    if max_linear_mps <= 0 or max_angular_rps <= 0:
      raise ValueError("max_linear_mps and max_angular_rps must be > 0")
    self.port_name = port
    self.baud = int(baud)
    self.device_id = int(device_id)
    self.input_topics = (command_topic,)
    self.encoder_topic = encoder_topic
    self.imu_topic = imu_topic
    self.battery_topic = battery_topic
    self.max_linear_mps = float(max_linear_mps)
    self.max_angular_rps = float(max_angular_rps)
    self.deadman_ns = int(deadman_s * 1e9)
    self.deadman_s = float(deadman_s)
    self.state_period_s = 1.0 / state_hz
    self.link_timeout_s = float(link_timeout_s)
    self.calibrate_gyro = bool(calibrate_gyro)
    self.backend_name = backend
    self._open_serial = open_serial or _open_serial
    self._port: Any = None
    self._bus: OpenCRBus | None = None
    self._bus_lock = threading.Lock()
    self._wake = threading.Condition()
    self._target = (0.0, 0.0)
    self._last_cmd_ns: int | None = None
    self._wanted = (0, 0)  # what the thread should have the board doing, in hundredths
    self._resend = True  # send it even if it hasn't changed
    self._ticked = 0.0
    self._stopping = False
    self._thread: threading.Thread | None = None
    self._latest: dict[str, Any] | None = None
    self._latest_seq = self._published_seq = 0
    self._last_rx = 0.0
    self._lost_reported = False
    self._error: str | None = None
    self.states = self.commands = 0

  def setup(self, ctx: NodeContext) -> None:
    if resolve_backend(self.backend_name) == "mock":
      self._port = SimulatedOpenCR(self.device_id)
      self.port_name = "simulated"
    else:
      if self.port_name == "auto":
        from robot_core.link import _detected_ports

        self.port_name = find_opencr_port(_detected_ports())
      self._port = self._open_serial(self.port_name, self.baud)
    self._bus = OpenCRBus(self._port, self.device_id)
    if self._bus.read(0, 2) is None:
      raise HardwareUnavailable(f"no answer from the OpenCR on {self.port_name}: check its power switch, the USB cable, and the TurtleBot3 firmware")
    self._send_velocity((0, 0))
    self._ticked = self._last_rx = time.monotonic()
    if self.port_name == "simulated":
      return  # stepped from tick, so a simulated clock stays repeatable
    if self.calibrate_gyro:
      self._bus.write(IMU_RECALIBRATE, b"\x01")
    self._thread = threading.Thread(target=self._loop, name="nervlynx-opencr", daemon=True)
    self._thread.start()

  def _send_velocity(self, hundredths: tuple[int, int]) -> bool:
    assert self._bus is not None
    with self._bus_lock:
      self.commands += 1
      return self._bus.write(CMD_VELOCITY, struct.pack("<6i", hundredths[0], 0, 0, 0, 0, hundredths[1]))

  def _read_state(self) -> None:
    assert self._bus is not None
    with self._bus_lock:
      block = self._bus.read(STATE, STATE_LENGTH)
    if block is not None:
      self._latest = decode_state(block)
      self._latest_seq += 1
      self._last_rx = time.monotonic()

  def _loop(self) -> None:
    try:
      sent: tuple[int, int] | None = None
      next_state = next_beat = time.monotonic()
      beat = 0
      while not self._stopping:
        now = time.monotonic()
        alive = now - self._ticked <= self.deadman_s
        wanted = self._wanted if alive else (0, 0)
        if wanted != sent or self._resend:
          self._resend = False
          sent = wanted if self._send_velocity(wanted) else None
        if now >= next_beat and alive:
          next_beat = now + 0.1
          with self._bus_lock:
            self._bus.write(HEARTBEAT, bytes((beat & 0xFF,)))  # type: ignore[union-attr]
          beat += 1
        if now >= next_state:
          next_state = max(next_state + self.state_period_s, now)
          self._read_state()
        with self._wake:
          if not self._resend and (self._wanted == sent or not alive) and not self._stopping:
            self._wake.wait(max(0.0, min(next_state, next_beat if alive else next_state) - time.monotonic()))
    except Exception as exc:  # noqa: BLE001 - reported from the executor thread
      self._error = f"{type(exc).__name__}: {exc}"

  def on_message(self, msg: RuntimeMessage, ctx: NodeContext) -> Iterable[Output] | None:
    try:
      linear, angular = float(msg.payload.get("linear", 0.0)), float(msg.payload.get("angular", 0.0))
    except (TypeError, ValueError):
      linear = math.nan
      angular = 0.0
    if not (math.isfinite(linear) and math.isfinite(angular)):
      ctx.fault(f"opencr rejected drive command {msg.payload!r}", kind="bad_command")
      return None
    self._target = (max(-1.0, min(1.0, linear)), max(-1.0, min(1.0, angular)))
    self._last_cmd_ns = ctx.now_ns
    self._apply(ctx, send=True)
    return None

  def _apply(self, ctx: NodeContext, send: bool = False) -> None:
    fresh = self._last_cmd_ns is not None and ctx.now_ns - self._last_cmd_ns <= self.deadman_ns
    linear, angular = self._target if fresh and not ctx.estop_engaged else (0.0, 0.0)
    wanted = (int(round(linear * self.max_linear_mps * 100)), int(round(angular * self.max_angular_rps * 100)))
    if self._thread is None:
      self._wanted = wanted
      self._send_velocity(wanted)
      return
    with self._wake:
      send = send or wanted != self._wanted
      self._wanted = wanted
      if send:
        self._resend = True
        self._wake.notify()

  def tick(self, ctx: NodeContext) -> Iterable[Output] | None:
    self._ticked = time.monotonic()
    if self._error is not None:
      error, self._error = self._error, None
      raise HardwareUnavailable(f"opencr on {self.port_name} stopped: {error}")
    self._apply(ctx)
    if self._thread is None:
      self._read_state()
    silent = time.monotonic() - self._last_rx
    if silent > self.link_timeout_s and not self._lost_reported:
      self._lost_reported = True
      ctx.fault(f"opencr: no answer from the board on {self.port_name} for {silent:.1f} s (check its power and the USB cable)", kind="link", severity="error")
    elif silent <= self.link_timeout_s:
      self._lost_reported = False
    state, seq = self._latest, self._latest_seq
    if state is None or seq == self._published_seq:
      return None
    self._published_seq = seq
    self.states += 1
    return [
      (self.encoder_topic, "EncoderTicks", dict(state["encoders"])),
      (self.imu_topic, "Imu", state["imu"]),
      (self.battery_topic, "Battery", state["battery"]),
    ]

  def _halt(self) -> None:
    self._target = (0.0, 0.0)
    self._last_cmd_ns = None
    self._wanted = (0, 0)
    self._resend = True
    if self._bus is not None and self._port is not None:
      self._send_velocity((0, 0))

  def safe_stop(self, ctx: NodeContext) -> None:
    self._halt()

  def hard_stop(self) -> None:
    self._halt()

  def teardown(self, ctx: NodeContext) -> None:
    with self._wake:
      self._stopping = True
      self._wake.notify()
    if self._thread is not None:
      self._thread.join(timeout=1.0)
    if self._port is not None:
      self._halt()
      self._port.close()
      self._port = None

  def status(self) -> dict[str, Any]:
    latest = self._latest or {}
    return {
      "port": self.port_name,
      "connected": self._port is not None and time.monotonic() - self._last_rx <= self.link_timeout_s,
      "states": self.states,
      "commands": self.commands,
      "errors": self._bus.errors if self._bus else 0,
      "encoders": latest.get("encoders"),
      "battery": latest.get("battery"),
      "motors_ok": None if not latest else latest["device_status"] >= 0,
    }
