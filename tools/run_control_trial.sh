#!/usr/bin/env bash
# One isolated, headless Fortress replay. Takes a snapshot of the input YAML,
# never launches real.launch.py or any hardware driver.
set -euo pipefail
if (( $# < 4 || $# > 6 )); then
  echo "Usage: ROS_DOMAIN_ID=95 $0 INPUT_DIR OUT_DIR CONTROLLERS_YAML PROFILE [SCENARIO [MEASUREMENTS_NPZ]]" >&2
  exit 2
fi
[[ "${ROS_DOMAIN_ID:-}" =~ ^([89][0-9]|1[01][0-9]|120)$ ]] || { echo "Choose a dedicated ROS_DOMAIN_ID in 80–120" >&2; exit 2; }
input="$(realpath -e "$1")"
out="$(realpath -m "$2")"
yaml="$(realpath -e "$3")"
profile="$4"
scenario="${5:-off}"
extra=()
if [[ "$scenario" != off ]]; then
  [[ $# == 6 ]] || { echo "Measurement file required" >&2; exit 2; }
  measurements="$(realpath -e "$6")"
  extra+=("measurement_file:=$measurements")
fi
cd "$(dirname "$0")/.."
source src/custom_dog_control/scripts/env.sh
export ROS_LOCALHOST_ONLY=1 IGN_PARTITION="qr_trial_${ROS_DOMAIN_ID}_$$"
export GZ_PARTITION="$IGN_PARTITION" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export CUSTOM_DOG_WBC_REPLAY=1 CUSTOM_DOG_CYCLE_TRACE_DIR="$out/trace"
# Refuse to share a graph with another controller, joystick or simulator.
# No CLI daemon is started for this check.
/usr/bin/python3 - <<'PY'
import rclpy
rclpy.init()
node = rclpy.create_node('fortress_trial_preflight')
import time
time.sleep(1.)
if set(node.get_node_names()) - {node.get_name()}:
    raise SystemExit('Dedicated replay domain is already in use')
node.destroy_node()
rclpy.shutdown()
PY
mkdir -p "$(dirname "$out")"
mkdir "$out" "$out/trace"
export ROS_LOG_DIR="$out/ros"
prefix="$(ros2 pkg prefix custom_dog_control)"
desc="$(ros2 pkg prefix custom_dog_description)"
export IGN_GAZEBO_RESOURCE_PATH="$desc/share:${IGN_GAZEBO_RESOURCE_PATH:-}"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}"
sha256sum "$prefix/lib/libcustom_dog_control_nmpc_wbc_controller.so" "$yaml" "$input/joy.json" > "$out/inputs.sha256"
if [[ "$scenario" != off ]]; then sha256sum "$measurements" >> "$out/inputs.sha256" || exit 1; fi
printf '%s\n' "$profile" "$scenario" > "$out/profile"
forward_cap=$(/usr/bin/python3 - "$yaml" "$out" <<'PY'
import sys, yaml
from pathlib import Path
from xml.etree import ElementTree as ET
out = Path(sys.argv[2])
config = yaml.safe_load(Path(sys.argv[1]).read_text())
if config['controller_manager']['ros__parameters']['update_rate'] != 250:
    raise SystemExit('This replay requires a 250 Hz profile')
config['nmpc_wbc_controller']['ros__parameters']['simulation_control_trace'] = True
(out/'controllers.yaml').write_text(yaml.safe_dump(config))
world = ET.parse('src/custom_dog_control/worlds/flat_fortress.sdf')
world.find('.//real_time_factor').text = '0.28'
world.write(out/'world.sdf')
print(config['nmpc_wbc_controller']['ros__parameters']['velocity_limit_x'])
PY
)
setsid ros2 launch custom_dog_control fortress.launch.py gui:=false partition:="$IGN_PARTITION" \
  world:="$out/world.sdf" controllers_file:="$out/controllers.yaml" actuator_model:=motor_pd \
  mpc_frequency_hz:=50 mpc_solver_threads:=3 simulation_imu_rate_hz:=200 legacy_joy_layout:=true \
  use_sim_ground_truth:=false control_profile:="$profile" measurement_scenario:="$scenario" \
  "${extra[@]}" >"$out/launch.log" 2>&1 &
server=$!
cleanup_trial() {
  kill -INT -- "-$server" 2>/dev/null || true
  wait "$server" 2>/dev/null || true
}
trap cleanup_trial EXIT
quiet=()
if [[ "$(/usr/bin/python3 -c 'import sys,json; print(json.load(open(sys.argv[1]))["standing_trot_enable"])' "$input/joy-source.json")" == False ]]; then quiet+=(--quiet); fi
/usr/bin/python3 tools/replay_fortress_joy.py "$out/replay" --input-dir "$input" --forward-cap "$forward_cap" \
  --max-horizontal-speed 1.40 --reverse-duration 2.0 --final-hold 1.2 "${quiet[@]}" >"$out/test.log" 2>&1 &
client=$!
status=0
wait -n -p completed "$server" "$client" || status=$?
if [[ "${completed:-}" != "$client" ]]; then
  kill -TERM "$client" 2>/dev/null || true
  wait "$client" 2>/dev/null || true
  echo "Simulator exited before replay, see $out/launch.log" >&2
  exit 1
fi
tail -3 "$out/test.log"
exit "$status"
