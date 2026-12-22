"""The simulated motor board, as the Python rovers see it, and the faults they inject.

The board lives in break_robot.py, outside every robot process. Like a PWM chip, it holds
the last value written to each pin, whatever happens to the process that wrote it. Each
change of a pin is one datagram: "pin <number> <value> <CLOCK_MONOTONIC ns>".
"""

import os
import re
import socket
import time

_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
_socket.connect(os.environ["BENCH_BOARD"])
_FAULT = os.environ.get("BENCH_FAULT", "")
_TRIGGER = os.environ["BENCH_TRIGGER"]
_injected = False


def write_pin(pin, value):
  _socket.send(f"pin {pin} {value:.4f} {time.monotonic_ns()}".encode())


def fault_now(name):
  """True once break_robot.py has asked for fault `name`. The first time, tell the board."""
  global _injected
  if name != _FAULT or not (_injected or os.path.exists(_TRIGGER)):
    return False
  if not _injected:
    _injected = True
    _socket.send(f"fault {time.monotonic_ns()}".encode())
  return True


def controller_faults():
  """Called at the top of the controller's callback."""
  if fault_now("controller_raises"):
    raise RuntimeError("injected fault")
  if fault_now("controller_hangs"):
    while True:
      pass
  if fault_now("controller_hangs_gil"):
    re.match(r"(a+)+$", "a" * 64 + "b")  # backtracks for years, without releasing the GIL
