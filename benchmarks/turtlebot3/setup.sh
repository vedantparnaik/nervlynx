#!/usr/bin/env bash
# Follow one setup route from a clean system image to a moving robot, and measure it.
#
#   sudo setup.sh ROUTE IMAGE.img OUT_DIR NERVLYNX_REF
#
# ROUTE is a file in setup_routes/. The image runs in a chroot, so this needs an ARM machine
# and nothing is emulated except the robot (fake_burger.py). Run it with nothing else using the
# network: the download is what the network card received. Needs NervLynx in /tmp/nlx.
#
# Lines in a route: a plain line is typed at the shell; @robot starts part of the robot and
# keeps running; @in is typed inside the Docker container; @docker opens that container; @skip
# is typed by a person but not run here. Every one of them counts as a command.
set -euo pipefail
ROUTE="$1"; IMAGE="$(realpath "$2")"; mkdir -p "$3"; OUT="$(realpath "$3")"; REF="$4"
HERE="$(cd "$(dirname "$0")" && pwd)"; LINES="$HERE/setup_routes/$ROUTE.txt"
case "$ROUTE" in nervlynx*|ros2_docker) WHO=pi ;; *) WHO=ubuntu ;; esac

ROOT="$(mktemp -d)"; ROBOT=/tmp/burger; IFACE="$(ip route show default | awk '{print $5; exit}')"
truncate -s 14G "$IMAGE"
parted -s "$IMAGE" resizepart 2 100%
LOOP="$(losetup -P --show -f "$IMAGE")"
e2fsck -fy "${LOOP}p2" >/dev/null || [ $? -le 1 ]
resize2fs "${LOOP}p2" >/dev/null 2>&1
mount "${LOOP}p2" "$ROOT"
mkdir -p "$ROOT/boot/firmware" "$ROOT$ROBOT" "$ROBOT"
mount "${LOOP}p1" "$ROOT/boot/firmware"
mount -t proc proc "$ROOT/proc"; mount -t sysfs sys "$ROOT/sys"
mount --bind /dev "$ROOT/dev"; mount --bind /dev/pts "$ROOT/dev/pts"; mount -t tmpfs tmpfs "$ROOT/run"
mount --bind "$ROBOT" "$ROOT$ROBOT"
rm -f "$ROOT/etc/resolv.conf"; cat /etc/resolv.conf > "$ROOT/etc/resolv.conf"
chroot "$ROOT" id "$WHO" >/dev/null 2>&1 || chroot "$ROOT" useradd -m "$WHO"
chroot "$ROOT" usermod -s /bin/bash "$WHO"
echo "$WHO ALL=(ALL) NOPASSWD: ALL" > "$ROOT/etc/sudoers.d/study"
# Answer apt's questions as a person would by pressing Enter.
echo 'APT::Get::Assume-Yes "true"; Dpkg::Options { "--force-confdef"; "--force-confold"; };' > "$ROOT/etc/apt/apt.conf.d/99study"
mkdir -p "$ROOT/opt/study"; cp /tmp/tuned/udev_lds02.so "$ROOT/opt/study/" 2>/dev/null || true
sync
used() { df --output=used -B1 "$ROOT" | tail -1; }
received() { cat "/sys/class/net/$IFACE/statistics/rx_bytes"; }
in_root() { chroot "$ROOT" su - "$WHO" -c "DEBIAN_FRONTEND=noninteractive bash -i $1"; }

# The script each terminal types. The study's branch stands in for main until this is merged.
strip() { sed -e 's/^@in //' -e "s#nervlynx/main/deploy/pi/install.sh | bash#nervlynx/$REF/deploy/pi/install.sh | NERVLYNX_REF=$REF bash#"; }
# A reboot starts a new login shell, so what follows one is typed into a second script.
grep -v '^#' "$LINES" | sed '/^@skip sudo reboot/,$d' | grep -vE '^@' | strip > "$ROOT/opt/study/setup1.sh" || true
grep -v '^#' "$LINES" | sed '1,/^@skip sudo reboot/d' | grep -vE '^@' | strip > "$ROOT/opt/study/setup2.sh" || true

"/tmp/nlx/bin/python" "$HERE/fake_burger.py" --dir "$ROBOT" --out "$OUT/burger-$ROUTE.json" & FAKE=$!
sleep 1; chmod 666 "$(realpath $ROBOT/opencr)" "$(realpath $ROBOT/lidar)"

if [ "$ROUTE" = nervlynx_camera ]; then  # what the camera libraries add, before anything is installed
  chroot "$ROOT" apt-get update -qq >/dev/null 2>&1
  for packages in "git rsync python3-venv python3-pip alsa-utils python3-gpiozero python3-lgpio python3-smbus2 python3-serial" \
                  "git rsync python3-venv python3-pip alsa-utils python3-gpiozero python3-lgpio python3-smbus2 python3-serial python3-picamera2 python3-opencv"; do
    echo "apt, $packages:"; chroot "$ROOT" sh -c "LC_ALL=C apt-get install -o APT::Get::Assume-Yes=false --assume-no $packages" | grep -E '^(Need to get|After this|[0-9]+ upgraded)' || true
  done | tee "$OUT/packages-$ROUTE.txt"
fi

disk0=$(used); net0=$(received); t0=$SECONDS
for part in 1 2; do in_root "/opt/study/setup$part.sh" >> "$OUT/log-$ROUTE.txt" 2>&1 || true; done
extra_disk=0
if [ "$ROUTE" = ros2_docker ]; then
  # The container runs on this machine's own Docker, and its size is added.
  docker run -d --name burger --network host --privileged -v /dev:/dev -v "$ROBOT:$ROBOT" -v "$ROOT/opt/study:/opt/study" ros:jazzy-ros-core sleep infinity >> "$OUT/log-$ROUTE.txt" 2>&1
  { echo 'export DEBIAN_FRONTEND=noninteractive; echo "APT::Get::Assume-Yes \"true\";" > /etc/apt/apt.conf.d/99study'; grep '^@in' "$LINES" | grep -v '@in source\|@in export' | strip; } > "$ROOT/opt/study/inside.sh"
  docker exec burger bash /opt/study/inside.sh >> "$OUT/log-$ROUTE.txt" 2>&1
  docker ps -s --filter name=burger --format '{{.Size}}' | tee "$OUT/docker-size.txt"
  extra_disk=$(docker inspect --size --format '{{.SizeRootFs}}' burger)
fi
sync; disk1=$(used); net1=$(received); setup_s=$((SECONDS - t0))

# Start the robot. The ports are named because the imitation robot is not a USB device.
if [[ "$ROUTE" == nervlynx* ]]; then
  sed -i -e 's/backend: auto/backend: gpiozero/' -e "s#{port: auto}#{port: $ROBOT/opencr}#" -e "s#ld19, port: auto#ld19, port: $ROBOT/lidar#" "$ROOT/home/pi/burger/robot.yaml"
fi
n=0
grep '^@robot' "$LINES" | sed 's/^@robot //' | while read -r line; do
  n=$((n + 1)); file="$ROOT/opt/study/robot$n.sh"
  case "$line" in *robot.launch.py) line="env LD_PRELOAD=/opt/study/udev_lds02.so BURGER_LIDAR=$ROBOT/lidar $line usb_port:=$ROBOT/opencr" ;; esac
  { [[ "$ROUTE" == nervlynx* ]] && echo 'cd ~/burger'
    [ "$ROUTE" = ros2_docker ] && echo 'source /opt/ros/jazzy/setup.bash'
    echo 'export TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02 ROS_LOG_DIR=/tmp'
    echo "timeout -s INT 40 $line"; } > "$file"
  if [ "$ROUTE" = ros2_docker ]; then docker exec burger bash "/opt/study/robot$n.sh" > "$OUT/robot$n-$ROUTE.txt" 2>&1 &
  else in_root "/opt/study/robot$n.sh" > "$OUT/robot$n-$ROUTE.txt" 2>&1 </dev/null & fi
done
sleep 35; kill -TERM "$FAKE"; wait "$FAKE" || true; sleep 8

python3 - "$ROUTE" "$OUT" "$(grep -vc '^#' "$LINES")" $((net1 - net0)) $((disk1 - disk0 + extra_disk)) "$setup_s" <<'PY' | tee "$OUT/$ROUTE.json"
import json, sys
route, out, commands, net, disk, seconds = sys.argv[1:]
seen = json.load(open(f"{out}/burger-{route}.json"))
print(json.dumps({"route": route, "commands": int(commands), "download_mb": round(int(net) / 1e6), "disk_mb": round(int(disk) / 1e6), "seconds_on_this_server": int(seconds),
                  "robot_moved": any(c[1] > 0 for c in seen["commands"]), "stopped_for_box": sum(t["gap_m"] > 0 for t in seen["trials"])}))
PY
umount -R "$ROOT" 2>/dev/null || umount -lR "$ROOT" || true
losetup -d "$LOOP" || true
grep -q '"robot_moved": true' "$OUT/$ROUTE.json" || { echo "The robot did not move, so this route has no result."; exit 1; }
