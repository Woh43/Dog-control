# ROS 2 source packages

[简体中文](README.md) | **English**

This workspace maintains the basic NMPC + WBC velocity-control chain. Development and integration target `RC2027`; configuration, setup, launch instructions, and validation limits are maintained in the [workspace README](../README_EN.md). Documentation reviewed 2026-11-16.

| Directory | Role |
| --- | --- |
| [custom_dog_control](custom_dog_control/README.md) | State estimation, OCS2 NMPC, Weighted WBC, state machine, ros2_control hardware, Fortress simulation, and tests |
| [custom_dog_description](custom_dog_description/README_EN.md) | Complete local 15.15 kg model, three URDFs, 17 STLs, battery correction, and provenance |
| [fdilink_ahrs](fdilink_ahrs/README.md) | Serial IMU driver. On 2026-12-01 this robot produced raw IMU at about 400 Hz and AHRS attitude at about 200 Hz |
| [serial_ros2](serial_ros2/README.md) | ROS package `serial`, used by the IMU driver, not the motor interface |
| `unitree_guide` | Historical reference excluded from current colcon builds by `COLCON_IGNORE` |

The active motor entry is [custom_dog_control/src/hardware/IOSDK.cpp](custom_dog_control/src/hardware/IOSDK.cpp), using the Unitree SDK. Total hip/thigh ratios are 6.33 and the calf ratio is 12.66. `third_party/legged_control`, `legged_wbc`, and qpOASES compile with the control package; the independent OCS2 underlay resides in [external/ocs2_ws](../external/README.md). Sources and revisions are recorded in the [dependency lock file](custom_dog_control/config/dependencies.lock.yaml).

Shared defaults are 250 Hz main control/WBC, 50 Hz NMPC, a 0.60 s Standing Trot cycle (350 ms of stance and 250 ms of swing per leg), 0.10 m planned clearance, and 0.32 m nominal height. The [controller parameter table](custom_dog_control/README.md) lists the joint gains by operating mode. A configured rate or successful simulation does not establish hardware deadlines or loaded-motion acceptance. The stick commands ±1.0 m/s fore-aft, ±0.8 m/s laterally and ±3.1415 rad/s in yaw. On hardware with Trot armed, pushing past the deadband with both translation axes below 0.03 m/s and no yaw requests stepping in place. Centering the sticks allows parking.

Precision foothold control and the `qr_*` packages were removed. RL training, policies, and deployment belong to the separate `himloco_custom_dog` repository. The robot has no sole contact sensors; planned/estimated contacts and SDK effort must not be described as measured sole forces.

Generated `build/`, `install/`, `log/`, CppAD caches, and external workspaces are not committed. Package READMEs describe their own interfaces; use the root README and [setup guide](../docs/setup.md) for cross-package operations.
