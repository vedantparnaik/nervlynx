# Raspberry Pi setup

## One command on Raspberry Pi OS

On a Pi 2 or newer, or a Zero 2 W, with Raspberry Pi OS Bookworm or Trixie (Lite is fine),
32-bit or 64-bit. The original Pi 2 needs the 32-bit version.

```bash
curl -fsSL https://raw.githubusercontent.com/vedantparnaik/nervlynx/main/deploy/pi/install.sh | bash
```

It installs the GPIO, I2C, and serial libraries from apt; creates `~/.venv` with
`--system-site-packages` so it can use them (Bookworm doesn't allow system-wide `pip`);
installs NervLynx into it, with the prebuilt [C++ core](../../core_cpp/README.md)
from the latest release when there is one, and puts it on your `PATH`; turns on I2C and SPI; adds you to
the `gpio`, `i2c`, `spi`, `dialout`, `video`, and `audio` groups; lets your services start
at boot (`loginctl enable-linger`); and ends with `nervlynx doctor`. Reboot once
afterwards. Running it again upgrades NervLynx in place.

| Option | Does |
| --- | --- |
| `--with camera,ai,voice,mesh` | Also install the camera libraries (picamera2 and OpenCV, about 330 MB to download and 1.3 GB on disk), object detection (ONNX Runtime, and the camera libraries), on-robot voice (Vosk, espeak-ng), or the Zenoh mesh |
| `--hostname my-rover` | Rename the Pi so it is `my-rover.local` on the network |
| `--ref v0.3.0` | Install a particular branch, tag, or commit |
| `--source PATH` | Install from a checkout instead of GitHub |
| `--no-interfaces` | Leave the I2C and SPI settings alone |

Pass options through the pipe with `bash -s --`, for example
`curl -fsSL .../install.sh | bash -s -- --with ai --hostname my-rover`.

CI runs this script on Ubuntu for every change (where the Pi-only steps are skipped). It
has not yet been run on each Pi model.

### 32-bit, and the Raspberry Pi 2

[`check_image.sh`](check_image.sh) runs this script inside the official 32-bit images
(Bookworm and Trixie) on an emulated Cortex-A7, the original Pi 2's processor. With the
compiler taken away, NervLynx installs, its test suite passes, and every project template
passes `nervlynx test`. The same images then boot on QEMU's Raspberry Pi 2 board, with
their own kernel and just under 1 GB of memory, and run a robot. The `pi-32bit` workflow
repeats this.

- **It has not run on a real Pi 2.** Emulation says nothing about speed, and it has no GPIO
  pins, I2C devices, camera, or motors.
- **Object detection (`--with ai`) needs a 64-bit system**, because ONNX Runtime has no
  32-bit packages.
- **The Pi 1 and the original Zero are not supported or tested.** Their ARMv6 processor is older.

## A ready-made SD card image

The `pi-image` workflow builds Raspberry Pi OS Lite (64-bit, Trixie) with NervLynx already
installed, using [pi-gen](https://github.com/RPi-Distro/pi-gen) and the same installer
(`pi-gen/stage-nervlynx`). Run it from the repository's Actions tab (choose the NervLynx
version to put in it), or push a `v*` tag to attach the image to that release. Download
the `.img.xz` and flash it with [Raspberry Pi Imager](https://www.raspberrypi.com/software/)
("Use custom"), and set the username, password, Wi-Fi, and SSH in Imager's OS
customisation: the image has SSH off and asks for a user on first boot otherwise.
