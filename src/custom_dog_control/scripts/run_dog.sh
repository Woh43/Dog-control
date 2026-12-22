#!/usr/bin/env bash
set -euo pipefail

dog_launcher_dir="$(cd -P "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Desktop defaults precede explicit arguments so an operator can override them.
dog_launch_defaults=(
  require_physical_estop_confirmation:=false
  use_rviz:=false
  startup_alignment_enabled:=true
  trot_stop_recovery:=true
  compact_terminal:=true
)
# Introspection remains usable without starting nodes or opening any device.
for argument in "$@"; do
  if [[ "$argument" == --show-args || "$argument" == --help || "$argument" == -h ]]; then
    exec "${dog_launcher_dir}/run_real.sh" "${dog_launch_defaults[@]}" "$@"
  fi
done

echo 'RC2027 · 按提示 START 标定，LT+A 起身，LT+X 使能行走。'
echo 'LT+B 停稳后 PD 趴下（故障时仅复位），LT+Y 立即软件急停。'
# Release only this workspace's diagnostic processes before the controller
# opens the same UARTs. The watcher verifies PID/start-time/executable identity.
dog_watch_tool="${dog_launcher_dir}/../../../tools/motor_comms_watch.py"
if [[ -f "$dog_watch_tool" ]]; then
  python3 "$dog_watch_tool" stop --all
fi
# The desktop operator requested startup without a repeated confirmation.
# This disables only the manual prompt requirement; it does not claim a
# physical stop has been verified. Startup alignment is selected separately.
exec "${dog_launcher_dir}/run_real.sh" "${dog_launch_defaults[@]}" "$@"
