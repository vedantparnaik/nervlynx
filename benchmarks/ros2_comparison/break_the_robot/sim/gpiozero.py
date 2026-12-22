"""Stands in for gpiozero on a computer without GPIO: the parts the Python rovers use.

Pins go to the simulated motor board. As in the real gpiozero, a normal interpreter exit,
even after an uncaught exception, closes every device, which turns its pin off.
"""

import atexit

from bench_board import write_pin

_devices = []


class _OutputDevice:
  def __init__(self, pin, initial_value=0):
    self.pin = pin
    self._value = None
    self.value = initial_value
    _devices.append(self)

  @property
  def value(self):
    return self._value

  @value.setter
  def value(self, value):
    value = float(value)
    if value != self._value:
      self._value = value
      write_pin(self.pin, value)

  def close(self):
    self.value = 0


class DigitalOutputDevice(_OutputDevice):
  pass


class PWMOutputDevice(_OutputDevice):
  def __init__(self, pin, initial_value=0, frequency=100):
    super().__init__(pin, initial_value)


@atexit.register
def _shutdown():
  for device in _devices:
    device.close()
