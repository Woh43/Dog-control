#!/usr/bin/env bash
# Offline tools only. Keep ROS CLI and Gazebo on their system interpreter.
set -eo pipefail
cd "$(dirname "$0")/../.."
source src/custom_dog_control/scripts/env.sh
export OPENBLAS_NUM_THREADS=1
python=build/tune-env/bin/python
case "${1:-}" in
  build)
    mj="$("$python" -c 'import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent)')"
    cmake -S tools/tuning/native -B build/dog-mj -DCMAKE_BUILD_TYPE=Release -DMUJOCO="$mj"
    cmake --build build/dog-mj -j2
    ;;
  bags|tune|report|test_tuning)
    tool="$1"
    shift
    exec "$python" "tools/tuning/$tool.py" "$@"
    ;;
  *) echo "Usage: $0 {build|bags|tune|report|test_tuning} [args...]" >&2; exit 2;;
esac
