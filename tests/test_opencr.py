import os
import struct
import threading
import time

import pytest

from robot_core.hardware import HardwareUnavailable
from robot_core.live import LiveRuntime
from robot_core.opencr import CMD_VELOCITY, OpenCR, OpenCRBus, PacketParser, SimulatedOpenCR, find_opencr_port, packet
from robot_core.runtime import SimulatedClock


def runtime(node: OpenCR, **kwargs) -> tuple[LiveRuntime, dict[str, list]]:
  rt = LiveRuntime(seed=1, **kwargs)
  rt.add_node("base", node)
  seen: dict[str, list] = {t: [] for t in ("opencr.encoders", "imu", "battery")}
  for topic, messages in seen.items():
    rt.subscribe("probe", topic, messages.append)
  rt.start()
  return rt, seen


def advance(rt: LiveRuntime, seconds: float) -> None:
  for _ in range(int(round(seconds / 0.02))):
    rt.clock.advance_ms(20)
    rt.step()


def test_packets_match_the_robotis_protocol_examples() -> None:
  # Ping and Read from the Dynamixel Protocol 2.0 manual.
  assert packet(1, 0x01).hex(" ") == "ff ff fd 00 01 03 00 01 19 4e"
  assert packet(1, 0x02, bytes((132, 0, 4, 0))).hex(" ") == "ff ff fd 00 01 07 00 02 84 00 04 00 1d 15"


def test_parser_survives_noise_split_packets_and_stuffed_bytes() -> None:
  tricky = b"\x01\xff\xff\xfd\x00\x02"
  raw = packet(200, 0x55, tricky)
  broken = raw[:-1] + bytes((raw[-1] ^ 1,))
  parser = PacketParser()
  got = [p for byte in b"\x00\xff" + broken + raw + raw for p in parser.feed(bytes((byte,)))]
  assert got == [(200, 0x55, tricky)] * 2
  assert parser.bad_packets >= 1


def test_drives_the_board_in_real_units_and_publishes_its_sensors() -> None:
  node = OpenCR()
  rt, seen = runtime(node, clock=SimulatedClock())
  rt.publish_external("cmd.drive", "DriveCommand", {"linear": 1.0, "angular": 0.0})
  advance(rt, 0.1)
  assert node._port.velocity == (0.22, 0.0)
  assert seen["opencr.encoders"][-1].payload["left_ticks"] > 0
  assert seen["imu"][-1].payload["accel_mps2"] == [0.0, 0.0, 9.81]
  assert seen["battery"][-1].payload == {"voltage_v": 11.9, "percent": 97.0}


def test_stale_commands_and_estop_stop_the_wheels() -> None:
  node = OpenCR(deadman_s=0.1)
  rt, _ = runtime(node, clock=SimulatedClock())
  rt.publish_external("cmd.drive", "DriveCommand", {"linear": 1.0, "angular": 0.0})
  advance(rt, 0.04)
  assert node._port.velocity[0] == 0.22
  advance(rt, 0.2)
  assert node._port.velocity == (0.0, 0.0)
  rt.publish_external("cmd.drive", "DriveCommand", {"linear": 1.0, "angular": 0.0})
  rt.request_estop("test", source="test")
  advance(rt, 0.04)
  assert node._port.velocity == (0.0, 0.0)


class PtyBoard:
  """The simulated board behind a real serial port, answering from its own thread."""

  def __init__(self) -> None:
    import tty

    self.board = SimulatedOpenCR()
    self.master, slave = os.openpty()
    tty.setraw(self.master)
    tty.setraw(slave)
    self.path = os.ttyname(slave)
    self._slave = slave
    threading.Thread(target=self._serve, daemon=True).start()

  def _serve(self) -> None:
    while True:
      try:
        self.board.write(os.read(self.master, 4096))
        reply = self.board.read(4096)
        if reply:
          os.write(self.master, reply)
      except OSError:
        return


def wait_for(condition, timeout_s: float = 3.0) -> bool:
  deadline = time.monotonic() + timeout_s
  while time.monotonic() < deadline:
    if condition():
      return True
    time.sleep(0.01)
  return False


@pytest.mark.skipif(os.name != "posix", reason="needs a pseudo-terminal")
def test_over_a_real_serial_port_and_stops_when_the_executor_hangs() -> None:
  pytest.importorskip("serial")
  link = PtyBoard()
  node = OpenCR(port=link.path, backend="gpiozero", deadman_s=0.2, calibrate_gyro=False)
  node.setup(_Ctx())
  try:
    node.on_message(_Msg({"linear": 1.0, "angular": 0.0}), _Ctx())
    assert wait_for(lambda: link.board.velocity == (0.22, 0.0))
    assert wait_for(lambda: node._latest is not None and node._latest["encoders"]["left_ticks"] > 0)
    # Nothing calls tick from here on, as when the executor hangs.
    assert wait_for(lambda: link.board.velocity == (0.0, 0.0))
    beats = link.board.heartbeats
    assert beats > 0
    time.sleep(0.3)
    assert link.board.heartbeats == beats
  finally:
    node.teardown(_Ctx())


class _Ctx:
  estop_engaged = False
  now_ns = 0

  def fault(self, *args, **kwargs) -> None:
    pass


class _Msg:
  def __init__(self, payload) -> None:
    self.payload = payload


def test_a_silent_board_is_reported() -> None:
  board = SimulatedOpenCR()
  board.silent = True
  with pytest.raises(HardwareUnavailable, match="no answer from the OpenCR"):
    OpenCR(port="/dev/x", backend="gpiozero", open_serial=lambda port, baud: board).setup(_Ctx())
  assert OpenCRBus(board, timeout_s=0.01).write(CMD_VELOCITY, struct.pack("<6i", *[0] * 6)) is False


def test_port_detection() -> None:
  assert find_opencr_port([("/dev/ttyUSB0", "10c4:ea60"), ("/dev/ttyACM0", "0483:5740")]) == "/dev/ttyACM0"
  with pytest.raises(HardwareUnavailable, match="no OpenCR"):
    find_opencr_port([("/dev/ttyUSB0", "10c4:ea60")])
