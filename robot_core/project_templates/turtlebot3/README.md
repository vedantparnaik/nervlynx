# __PROJECT_NAME__

A TurtleBot3 Burger that drives forward and stops when something in front of it is closer
than half a metre. It uses the robot as ROBOTIS builds it: the OpenCR board with its
TurtleBot3 firmware, and the LDS-02 scanner. Nothing needs reflashing.

**Not yet run on a real TurtleBot3.** It has been tested against a program that imitates the
board and the scanner over serial.

## Try it in the simulator

```bash
nervlynx sim
```

Open http://127.0.0.1:9120/. The simulated robot is a stand-in of about the same size, not a
model of the Burger. `nervlynx test` runs a repeatable 20 seconds and fails if it hits the wall.

## Change the behaviour

Edit `nodes/obstacle.py`. It gets the newest `scan` and returns a drive command as a
fraction of the robot's top speed.

## On the TurtleBot3's Raspberry Pi

Plug in the OpenCR and the scanner over USB, switch the robot on, and lift its wheels off
the ground for the first run:

```bash
nervlynx doctor
nervlynx run      # dashboard at http://<pi-name>.local:9120/
```

The motors stop if the scanner goes quiet, if commands stop, or when you press E-STOP. An
older Burger with the LDS-01 scanner needs a different driver, which NervLynx doesn't have.
