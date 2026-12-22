"""A TurtleBot3 Burger with no hardware: its OpenCR board and LDS-02 scanner on two serial ports.

Both NervLynx and ROBOTIS's own ROS 2 packages open these ports as if a robot were plugged
in, and get the same bytes. The robot drives down a corridor towards a box. Once it has
stood still in front of the box for a second, the box moves 1.2 m further on: one trial.
Every velocity command that reaches the board is written down.

  python3 fake_burger.py --dir /tmp/burger --out burger.json     # until SIGINT or SIGTERM

Makes /tmp/burger/opencr and /tmp/burger/lidar. Needs NervLynx on the path for its packet code.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import select
import signal
import time
import tty
from pathlib import Path

from robot_core.lidar import ld_packet
from robot_core.opencr import SimulatedOpenCR

SCAN_HZ, POINTS, PACKET = 10.0, 228, 12  # the LDS-02 takes about 2300 points a second
HALF_WIDTH_M, STEP_M, STAND_S = 1.0, 1.2, 1.0


def open_port(link: Path) -> tuple[int, int]:
  master, slave = os.openpty()
  tty.setraw(master)
  tty.setraw(slave)
  os.set_blocking(master, False)
  link.unlink(missing_ok=True)
  link.symlink_to(os.ttyname(slave))
  return master, slave  # the slave stays open so the port survives its reader restarting


def ranges_mm(gap_m: float) -> list[int]:
  """Clockwise from straight ahead: the box in front, corridor walls to the sides, open behind."""
  out = []
  for i in range(POINTS):
    angle = 2.0 * math.pi * i / POINTS
    ahead, side = math.cos(angle), abs(math.sin(angle))
    wall = HALF_WIDTH_M / side if side > 1e-6 else 9.0
    end = gap_m / ahead if ahead > 1e-6 else (4.0 / -ahead if ahead < -1e-6 else 9.0)
    out.append(int(1000 * min(9.0, wall, end)))
  return out


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--dir", type=Path, required=True)
  parser.add_argument("--out", type=Path, required=True)
  args = parser.parse_args()
  args.dir.mkdir(parents=True, exist_ok=True)
  board_fd, _keep1 = open_port(args.dir / "opencr")
  lidar_fd, _keep2 = open_port(args.dir / "lidar")
  running = True

  def stop(*_: object) -> None:
    nonlocal running
    running = False

  signal.signal(signal.SIGINT, stop)
  signal.signal(signal.SIGTERM, stop)

  board = SimulatedOpenCR(auto_advance=False)
  commands: list[tuple[float, float, float]] = []  # seconds, m/s, rad/s
  board.on_command = lambda linear, angular: commands.append((round(time.monotonic() - t0, 4), linear, angular))
  t0 = last = next_packet = time.monotonic()
  gap, stood_since, sent, scan = STEP_M, None, 0, ranges_mm(STEP_M)
  trials: list[dict[str, float]] = []
  while running:
    now = time.monotonic()
    board.advance(now - last)
    linear = board.velocity[0]
    gap -= linear * (now - last)
    last = now
    if commands and linear == 0.0 and gap < 1.0:
      stood_since = stood_since or now
      if now - stood_since >= STAND_S:
        trials.append({"t": round(now - t0, 3), "gap_m": round(gap, 4)})
        gap += STEP_M
        stood_since = None
    else:
      stood_since = None
    if gap <= 0.0:  # hit the box
      trials.append({"t": round(now - t0, 3), "gap_m": 0.0})
      gap = STEP_M
    if now >= next_packet:
      next_packet += PACKET / POINTS / SCAN_HZ
      if sent % POINTS == 0:
        scan = ranges_mm(gap)
      i = sent % POINTS
      step = 360.0 / POINTS
      data = ld_packet(i * step, (i + PACKET - 1) * step, scan[i : i + PACKET], stamp_ms=int(now * 1000))
      sent += PACKET
      try:
        os.write(lidar_fd, data)
      except BlockingIOError:
        pass  # nobody is reading
    ready, _, _ = select.select([board_fd], [], [], max(0.0, min(next_packet - time.monotonic(), 0.01)))
    if ready:
      try:
        board.write(os.read(board_fd, 4096))
      except BlockingIOError:
        continue
      while board.in_waiting:
        os.write(board_fd, board.read(1024))
  args.out.write_text(json.dumps({"commands": commands, "trials": trials, "heartbeats": board.heartbeats, "ran_s": time.monotonic() - t0}))


if __name__ == "__main__":
  main()
