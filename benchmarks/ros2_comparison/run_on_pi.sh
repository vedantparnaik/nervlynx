#!/usr/bin/env bash
# Run the ROS 2 comparison on a Raspberry Pi 4 or newer, from start to finish.
#
#   curl -fsSL https://raw.githubusercontent.com/vedantparnaik/nervlynx/main/benchmarks/ros2_comparison/run_on_pi.sh | sudo bash
#
# Works on any Linux with a 64-bit ARM kernel, even under a 32-bit system: everything is installed in an Ubuntu 24.04 folder (a chroot)
# under /opt/nervlynx-bench, because that is what the official ROS 2 packages are built for. It
# needs root, 4 GB of free disk, and about 75 minutes, and carries on if you disconnect. Leave the
# Pi otherwise idle. Results: /opt/nervlynx-bench/results.tar.gz
#
# While it runs, the processor is held at full speed (the "performance" governor), then put back.
# Settings: REF (branch, tag, or commit), QUICK=1 (a short check of everything, not for results).
# To remove it all: sudo bash /opt/nervlynx-bench/run_on_pi.sh remove
set -euo pipefail

DIR=/opt/nervlynx-bench
ROOT=$DIR/ubuntu
REF="${REF:-main}"
QUICK="${QUICK:-}"
UBUNTU=https://cdimage.ubuntu.com/ubuntu-base/releases/24.04/release
GOVERNORS=(/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor)

say() { echo "[$(date +%H:%M:%S)] $*"; }
die() { echo "error: $*" >&2; exit 1; }

unmount_all() {
  local m
  for m in dev/shm dev/pts dev sys proc; do
    if mountpoint -q "$ROOT/$m"; then umount "$ROOT/$m"; fi
  done
}

# ---- 1. checks, then start the rest in the background

launch() {
  [ "$(id -u)" = 0 ] || die "run this as root (sudo)"
  [ "$(uname -m)" = aarch64 ] || die "this needs a 64-bit ARM kernel; reinstall with a 64-bit image"
  [ -r /proc/self/schedstat ] && [ -r /proc/self/smaps_rollup ] || die "this kernel does not report per-thread CPU time or PSS"
  if [ -f "$DIR/pid" ] && kill -0 "$(cat "$DIR/pid")" 2>/dev/null; then
    die "already running; follow it with: tail -f $DIR/log.txt"
  fi
  mkdir -p "$DIR"
  [ "$(df --output=avail -m "$DIR" | tail -1)" -ge 4000 ] || die "needs 4 GB of free disk"
  if [ -f "${BASH_SOURCE[0]:-}" ]; then
    [ "$(realpath "${BASH_SOURCE[0]}")" = "$DIR/run_on_pi.sh" ] || cp "${BASH_SOURCE[0]}" "$DIR/run_on_pi.sh"
  else  # piped from curl
    curl -fsSL -o "$DIR/run_on_pi.sh" "https://raw.githubusercontent.com/vedantparnaik/nervlynx/$REF/benchmarks/ros2_comparison/run_on_pi.sh"
  fi
  rm -f "$DIR/results.tar.gz"
  REF="$REF" QUICK="$QUICK" setsid nohup bash "$DIR/run_on_pi.sh" work > "$DIR/log.txt" 2>&1 < /dev/null &
  echo $! > "$DIR/pid"
  echo "Started. It takes about 75 minutes, and you can disconnect."
  echo "Progress: tail -f $DIR/log.txt"
  echo "It is finished when the last line says DONE. Results: $DIR/results.tar.gz"
}

# ---- 2. outside the chroot: Ubuntu, the governor, and a record of the board's state

board_state() {
  echo "time: $(date -u +%FT%TZ)"
  echo "model: $(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)"
  echo "os: $(. /etc/os-release; echo "$PRETTY_NAME")"
  echo "kernel: $(uname -r) $(uname -m), page size $(getconf PAGESIZE)"
  echo "governor: $(cat "${GOVERNORS[0]}" 2>/dev/null || echo unknown)"
  echo "cpu_khz: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || echo unknown)"
  echo "temperature_mc: $(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo unknown)"
  echo "throttled: $(vcgencmd get_throttled 2>/dev/null || echo unknown)"
  echo "load: $(cat /proc/loadavg)"
  free -m
}

cleanup() {
  local status=$?
  if [ -n "${WATCHER:-}" ]; then kill "$WATCHER" 2>/dev/null || true; fi
  if [ -n "${OLD_GOVERNOR:-}" ]; then
    for g in "${GOVERNORS[@]}"; do echo "$OLD_GOVERNOR" > "$g" || true; done
  fi
  unmount_all || true
  if [ -d "$ROOT/out" ]; then
    cp "$DIR/log.txt" "$ROOT/out/log.txt" 2>/dev/null || true
    tar -C "$ROOT" -czf "$DIR/results.tar.gz" out
  fi
  rm -f "$DIR/pid"
  if [ "$status" = 0 ]; then say DONE; else say "FAILED (status $status). What it has so far is in $DIR/results.tar.gz"; fi
}

work() {
  trap cleanup EXIT
  unmount_all
  if [ ! -f "$ROOT/.unpacked" ]; then
    say "Downloading Ubuntu 24.04"
    curl -fsSL -o "$DIR/SHA256SUMS" "$UBUNTU/SHA256SUMS"
    local file
    file="$(grep -o 'ubuntu-base-24\.04[.0-9]*-base-arm64\.tar\.gz' "$DIR/SHA256SUMS" | sort -V | tail -1)"
    curl -fsSL -o "$DIR/$file" "$UBUNTU/$file"
    (cd "$DIR" && grep " \*$file\$" SHA256SUMS | sha256sum -c -)
    rm -rf "$ROOT"
    mkdir -p "$ROOT"
    tar -C "$ROOT" -xzf "$DIR/$file"
    rm "$DIR/$file"
    touch "$ROOT/.unpacked"
  fi
  rm -rf "$ROOT/out"
  mkdir -p "$ROOT/out"
  rm -f "$ROOT/etc/resolv.conf"
  cat /etc/resolv.conf > "$ROOT/etc/resolv.conf"
  cp "$DIR/run_on_pi.sh" "$ROOT/run_on_pi.sh"
  mount -t proc proc "$ROOT/proc"
  mount -t sysfs sys "$ROOT/sys"
  mount --bind /dev "$ROOT/dev"
  mount --make-private "$ROOT/dev"  # so the next two mounts stay out of the real /dev
  mount --bind /dev/pts "$ROOT/dev/pts"
  mount -t tmpfs tmpfs "$ROOT/dev/shm"  # Fast DDS shares memory here

  in_ubuntu setup
  board_state > "$ROOT/out/board_before.txt"
  if [ -w "${GOVERNORS[0]}" ]; then
    OLD_GOVERNOR="$(cat "${GOVERNORS[0]}")"
    for g in "${GOVERNORS[@]}"; do echo performance > "$g" || true; done
  fi
  while sleep 60; do
    echo "$(date +%s) $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || echo -) $(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo -)"
  done > "$ROOT/out/clock_and_temperature.txt" & WATCHER=$!
  in_ubuntu measure
  board_state > "$ROOT/out/board_after.txt"
}

in_ubuntu() {
  chroot "$ROOT" /usr/bin/env -i HOME=/root PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 \
    DEBIAN_FRONTEND=noninteractive REF="$REF" QUICK="$QUICK" bash /run_on_pi.sh "in_$1"
}

# ---- 3. inside the chroot

in_setup() {
  say "Installing tools"
  apt-get update -qq
  apt-get install -yqq --no-install-recommends ca-certificates curl python3 python3-venv python3-dev build-essential cmake
  if ! curl -fsS -m 20 -o /dev/null https://github.com; then
    # An IPv6-only host reaches GitHub through its provider's NAT64. These are Mythic Beasts' resolvers.
    say "Cannot reach GitHub; trying Mythic Beasts' NAT64 resolvers"
    printf 'nameserver 2a00:1098:0:80:1000:3b:0:1\nnameserver 2a00:1098:0:82:1000:3b:0:1\n' > /etc/resolv.conf
    curl -fsS -m 20 -o /dev/null https://github.com || die "cannot reach github.com from here"
  fi

  say "Installing ROS 2 Jazzy"
  local release
  release="$(curl -fsSLI -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest)"
  release="${release##*/}"
  curl -fsSL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$release/ros2-apt-source_$release.noble_all.deb"
  apt-get install -yqq /tmp/ros2-apt-source.deb
  apt-get update -qq
  apt-get install -yqq --no-install-recommends ros-jazzy-ros-core ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rmw-cyclonedds-cpp

  say "Installing NervLynx ($REF) and its C++ core"
  rm -rf /src /opt/nlx /tmp/rover
  mkdir -p /src
  curl -fsSL -o /tmp/nervlynx.tar.gz "https://github.com/vedantparnaik/nervlynx/archive/$REF.tar.gz"
  tar -C /src -xzf /tmp/nervlynx.tar.gz --strip-components=1
  python3 -m venv /opt/nlx
  /opt/nlx/bin/pip install -q /src /src/core_cpp

  say "Building the ROS 2 C++ version"
  ros_env
  cmake -S /src/benchmarks/ros2_comparison/rclcpp_rover -B /tmp/rover
  cmake --build /tmp/rover
  {
    echo "nervlynx $REF $(python3 -c 'import tarfile; print(tarfile.open("/tmp/nervlynx.tar.gz").pax_headers.get("comment"))')"
    dpkg-query -W ros-jazzy-rclpy ros-jazzy-rclcpp ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rmw-cyclonedds-cpp python3
  } > /out/versions.txt
  lscpu > /out/lscpu.txt
}

ros_env() { set +u; source /opt/ros/jazzy/setup.bash; set -u; }

compare() {
  python3 /src/benchmarks/ros2_comparison/compare.py --nervlynx-bin /opt/nlx/bin --rover /tmp/rover/rover "$@"
}

in_measure() {
  ros_env
  local one=(nervlynx nervlynx_cpp nervlynx_bare nervlynx_cpp_bare rclpy rclpy_events rclcpp rclcpp_events rclpy_cyclone rclcpp_cyclone)
  local five=(nervlynx_mesh rclpy_multi rclcpp_multi)
  local five_cyclone=(rclpy_multi_cyclone rclcpp_multi_cyclone)
  say "Trying every variant once"
  compare --repeats 1 --seconds 2 --warmup-s 10 --only "${one[@]}" "${five[@]}" "${five_cyclone[@]}" > /out/table_trial.md
  if [ -n "$QUICK" ]; then
    compare --repeats 1 --seconds 2 --warmup-s 5 --scale 10 --only "${one[@]}" "${five[@]}" --output-json /out/quick_x10.json > /out/table_quick_x10.md
    say "Quick check finished; these are not results"
    return
  fi
  say "Measuring at the normal rates (about 30 minutes)"
  compare --repeats 5 --seconds 10 --warmup-s 10 --output-json /out/pi_rates_x1.json --only "${one[@]}" "${five[@]}" "${five_cyclone[@]}" > /out/table_x1.md || say "some runs failed; see pi_rates_x1.json"
  say "Measuring at ten times the rates (about 15 minutes)"
  compare --repeats 3 --seconds 10 --warmup-s 10 --scale 10 --output-json /out/pi_rates_x10.json --only "${one[@]}" "${five[@]}" > /out/table_x10.md || say "some runs failed; see pi_rates_x10.json"
}

remove() {
  [ "$(id -u)" = 0 ] || die "run this as root (sudo)"
  if [ -f "$DIR/pid" ] && kill -0 "$(cat "$DIR/pid")" 2>/dev/null; then die "still running"; fi
  unmount_all
  if grep -q " $ROOT/" /proc/mounts; then die "something is still mounted under $ROOT"; fi
  rm -rf --one-file-system "$DIR"
}

case "${1:-launch}" in
  launch | work | in_setup | in_measure | remove) "${1:-launch}" ;;
  *) die "unknown command $1" ;;
esac
