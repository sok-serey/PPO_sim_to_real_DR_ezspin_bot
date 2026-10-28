#!/usr/bin/env bash
# Copy the EzSpin hardware drivers (IMU, CAN, pinouts, MPU6050 library) into the
# RL sketch, unchanged. These copies are git-ignored; rerun after pulling EzSpin.
#
#   deploy/sync_ezspin.sh [path/to/ezspin_balancing_bot-]   (default: ../ezspin_balancing_bot-)
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
src="${1:-$here/../../ezspin_balancing_bot-}/ezspin_robot_balancing"
dst="$here/ezspin_rl_balancer"

if [[ ! -f "$src/imu.cpp" ]]; then
  echo "EzSpin firmware not found at $src" >&2
  echo "clone it: git clone https://github.com/sok-serey/ezspin_balancing_bot-.git" >&2
  exit 1
fi

cp "$src"/{imu.h,imu.cpp,can.h,can.cpp,balancer_pinouts.h} "$dst/"
rm -rf "$dst/src"
cp -r "$src/src" "$dst/src"
rm -rf "$dst/src/MPU6050/Examples"   # example .ino files would confuse the build
echo "copied EzSpin drivers from $src into $dst"
