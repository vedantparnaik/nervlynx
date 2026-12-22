#!/usr/bin/env bash
# Run the NervLynx installer inside an official 32-bit Raspberry Pi OS image, on an
# emulated Cortex-A7 (the original Raspberry Pi 2's CPU), then use what it installed.
# With --boot, also start the image's own kernel on QEMU's Raspberry Pi 2 board.
#
#   sudo deploy/pi/check_image.sh IMAGE.img OUTPUT_DIR [--wheels DIR] [--boot]
#
# Needs Linux and qemu-user-static (and qemu-system-arm for --boot). It changes IMAGE.
# Emulation shows that this installs and runs. It says nothing about speed on a real Pi,
# and there are no GPIO pins, I2C devices or motors to drive.
set -euo pipefail

IMAGE="$(realpath "$1")"; mkdir -p "$2"; OUT="$(realpath "$2")"; shift 2
WHEELS=""; BOOT=0
while [ $# -gt 0 ]; do
  case "$1" in
    --wheels) WHEELS="$(realpath "$2")"; shift 2 ;;
    --boot) BOOT=1; shift ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
ROOT="$(mktemp -d)"
LOOP=""
cleanup() {
  umount -R "$ROOT" 2>/dev/null || true
  if [ -n "$LOOP" ]; then losetup -d "$LOOP" 2>/dev/null || true; fi
}
trap cleanup EXIT

# sudo inside the image needs an emulator that passes on a program's setuid bit (flag C).
if [ -e /proc/sys/fs/binfmt_misc/qemu-arm ]; then echo -1 > /proc/sys/fs/binfmt_misc/qemu-arm; fi
printf '%s' ':qemu-arm:M::\x7f\x45\x4c\x46\x01\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x02\x00\x28\x00:\xff\xff\xff\xff\xff\xff\xff\x00\xff\xff\xff\xff\xff\xff\xff\xff\xfe\xff\xff\xff:/usr/bin/qemu-arm-static:CF' \
  > /proc/sys/fs/binfmt_misc/register

# Room for the installer. QEMU's SD card must be a power of two in size.
truncate -s 8G "$IMAGE"
parted -s "$IMAGE" resizepart 2 100%
LOOP="$(losetup -P --show -f "$IMAGE")"
e2fsck -fy "${LOOP}p2" >/dev/null || [ $? -le 1 ]
resize2fs "${LOOP}p2" >/dev/null 2>&1
mount "${LOOP}p2" "$ROOT"
mount "${LOOP}p1" "$ROOT/boot/firmware"
mount -t proc proc "$ROOT/proc"
mount -t sysfs sys "$ROOT/sys"
mount --bind /dev "$ROOT/dev"
mount --bind /dev/pts "$ROOT/dev/pts"
rm -f "$ROOT/etc/resolv.conf"; cat /etc/resolv.conf > "$ROOT/etc/resolv.conf"

# sudo drops the environment, and with it the choice of CPU.
echo 'Defaults env_keep += "QEMU_CPU"' > "$ROOT/etc/sudoers.d/qemu-cpu"
in_pi() { chroot "$ROOT" /usr/bin/env -i QEMU_CPU=cortex-a7 LANG=C.UTF-8 HOME=/root PATH=/usr/sbin:/usr/bin:/sbin:/bin "$@"; }
in_pi id pi >/dev/null 2>&1 || in_pi useradd -m pi
in_pi usermod -s /bin/bash pi  # an image that has not had its first boot has no login shell
echo 'pi ALL=(ALL) NOPASSWD: ALL' > "$ROOT/etc/sudoers.d/pi-check"
as_pi() { in_pi su - pi -c "export QEMU_CPU=cortex-a7 PATH=\$HOME/.venv/bin:\$PATH; $1"; }

{
  . "$ROOT/etc/os-release"; echo "os: $PRETTY_NAME"
  echo "userland: $(in_pi dpkg --print-architecture), $(in_pi getconf LONG_BIT)-bit"
  echo "machine: $(in_pi uname -m)"
  echo "python: $(in_pi python3 --version)"
  echo "compiler in the stock image: $(in_pi sh -c 'command -v gcc || echo none')"
} | tee "$OUT/system.txt"

mkdir "$ROOT/home/pi/nervlynx"
git -C "$REPO" -c safe.directory="$REPO" archive HEAD | tar -x -C "$ROOT/home/pi/nervlynx"
if [ -n "$WHEELS" ]; then cp -r "$WHEELS" "$ROOT/home/pi/wheels"; fi
in_pi chown -R pi: /home/pi

# With no compiler, anything that has no prebuilt package fails here instead of on someone's Pi.
for compiler in gcc g++; do
  if [ -e "$ROOT/usr/bin/$compiler" ]; then in_pi sh -c "chmod -x \$(readlink -f /usr/bin/$compiler)"; fi
done

echo "== installer"
as_pi 'bash ~/nervlynx/deploy/pi/install.sh --source ~/nervlynx' 2>&1 | tee "$OUT/install.txt"
as_pi 'pip list 2>/dev/null | grep -iE "nervlynx|yaml|typer"' | tee "$OUT/packages.txt"

echo "== every template: create, validate, test, simulate"
as_pi 'set -e; cd /tmp; for t in $(python -c "from robot_core.scaffold import TEMPLATES; print(*TEMPLATES)"); do
  nervlynx new "try-$t" --template "$t" --dir /tmp >/dev/null
  cd "/tmp/try-$t"; nervlynx validate >/dev/null; nervlynx test >/dev/null
  nervlynx sim --fast --duration-s 60 --strict --quiet >/dev/null; echo "$t: ok"
done' 2>&1 | tee "$OUT/templates.txt"

echo "== extras"
for extra in mesh:eclipse-zenoh ai:onnxruntime; do
  package="${extra#*:}"; extra="${extra%%:*}"
  if as_pi "pip install --only-binary :all: --dry-run $package" >"$OUT/extra-$extra.txt" 2>&1; then
    echo "$extra: prebuilt packages exist"
  else
    echo "$extra: NOT installable from prebuilt packages: $(grep -m1 ERROR "$OUT/extra-$extra.txt" || tail -1 "$OUT/extra-$extra.txt")"
  fi
done | tee "$OUT/extras.txt"

echo "== C++ core"
if [ -n "$WHEELS" ]; then
  as_pi 'pip install --quiet --no-deps --no-index --only-binary :all: --find-links ~/wheels nervlynx-core-cpp &&
    cd /tmp/try-obstacle-avoider && NERVLYNX_CORE=cpp nervlynx sim --fast --duration-s 60 --strict --quiet >/dev/null &&
    echo "prebuilt armv7l wheel: installs and runs"' 2>&1 | tee "$OUT/core.txt"
fi

echo "== test suite"
as_pi 'pip install --quiet pytest; cd ~/nervlynx; python -m pytest -q -p no:cacheprovider 2>&1 | tail -40' | tee "$OUT/pytest.txt" || true

if [ "$BOOT" -eq 1 ]; then
  echo "== boot on QEMU's Raspberry Pi 2 board"
  cat > "$ROOT/home/pi/boot-check.sh" <<'PI'
#!/bin/bash
mount -t proc proc /proc; mount -t sysfs sys /sys; mount -t tmpfs tmp /tmp; mount -t tmpfs run /run
mount -o remount,rw /; ip link set lo up
echo "RESULT model: $(tr -d '\0' </proc/device-tree/model)"
echo "RESULT kernel: $(uname -r) $(uname -m)"
echo "RESULT memory: $(grep MemTotal /proc/meminfo)"
echo "RESULT cpu: $(grep -m1 'model name' /proc/cpuinfo)"
su - pi -c 'export PATH=$HOME/.venv/bin:$PATH; nervlynx new boot --dir /tmp >/dev/null; cd /tmp/boot
nervlynx validate >/dev/null && echo "RESULT validate: ok"
nervlynx sim --fast --duration-s 20 --strict --quiet >/dev/null && echo "RESULT simulated robot: ok"
nervlynx sim --duration-s 10 --quiet >/dev/null && echo "RESULT live robot, real clock: ok"'
echo "RESULT done"; sync; echo b > /proc/sysrq-trigger; sleep 30
PI
  chmod +x "$ROOT/home/pi/boot-check.sh"
  cp "$ROOT/boot/firmware/kernel7.img" "$ROOT/boot/firmware/bcm2709-rpi-2-b.dtb" "$OUT/"
  sync; umount -R "$ROOT"; losetup -d "$LOOP"; LOOP=""
  timeout 1500 qemu-system-arm -M raspi2b -nographic -no-reboot \
    -kernel "$OUT/kernel7.img" -dtb "$OUT/bcm2709-rpi-2-b.dtb" \
    -drive "file=$IMAGE,if=sd,format=raw" \
    -append "earlycon=pl011,0x3f201000 console=ttyAMA0 root=/dev/mmcblk0p2 rootfstype=ext4 rootwait rw init=/home/pi/boot-check.sh" \
    </dev/null >"$OUT/boot-full.txt" 2>&1 || true
  rm -f "$OUT/kernel7.img" "$OUT/bcm2709-rpi-2-b.dtb"
  { grep -a RESULT "$OUT/boot-full.txt" || { echo "did not get as far as NervLynx"; tail -c 3000 "$OUT/boot-full.txt"; }; } | tee "$OUT/boot.txt"
  grep -qa 'RESULT done' "$OUT/boot-full.txt"
fi
