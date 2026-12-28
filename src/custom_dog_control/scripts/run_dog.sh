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

# Choose exactly once, before launching the hardware. An explicit source,
# event device or external /joy publisher takes precedence over discovery.
source_choice=
event_path=auto
start_joy=true
transport=lan
host=192.168.78.1
port=8443
for argument in "$@"; do
  case "$argument" in
    joy_source:=*) source_choice="${argument#*:=}" ;;
    joy_event_path:=*) event_path="${argument#*:=}" ;;
    start_joy:=*) start_joy="${argument#*:=}" ;;
    phone_transport:=*) transport="${argument#*:=}" ;;
    phone_lan_host:=*) host="${argument#*:=}" ;;
    phone_lan_port:=*) port="${argument#*:=}" ;;
  esac
done
if [[ -z "$source_choice" ]]; then
  source_choice=event
  if [[ "$event_path" == auto && "${start_joy,,}" != false && "$start_joy" != 0 ]]; then
    event_path="$(python3 "$dog_launcher_dir/gamepad_devices.py")"
    if [[ -n "$event_path" ]]; then
      dog_launch_defaults+=("joy_event_path:=$event_path")
    else
      source_choice=phone
    fi
  fi
  dog_launch_defaults+=("joy_source:=$source_choice")
fi
if [[ "$source_choice" == phone ]]; then
  dog_launch_defaults+=("phone_transport:=$transport" "phone_lan_host:=$host")
  if [[ "$transport" != ble ]]; then
    python3 "$dog_launcher_dir/phone_lan.py" "$host" "$port"
    echo "RC2027 · 手机手柄 https://$host:$port/  选择局域网连接。"
  else
    echo 'RC2027 · 手机蓝牙手柄。'
  fi
  echo '按提示完成预对位后再标定。Stance 起身，Trot 使能行走，Passive 趴下。'
else
  echo "RC2027 · 实体手柄 $event_path · 按提示 START 标定，LT+A 起身，LT+X 使能行走。"
  echo 'LT+B 停稳后 PD 趴下（故障时仅复位），LT+Y 立即软件急停。'
fi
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
