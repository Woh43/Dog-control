# Dog-control · NMPC + WBC

[简体中文](README.md) | **English**

A ROS 2 Humble workspace for model-based quadruped locomotion: state estimation, OCS2 NMPC, Weighted WBC, Gazebo Fortress simulation, and Unitree motor / FDILink IMU interfaces. The target platform is an Orange Pi 5 Plus / RK3588 running Ubuntu 22.04 ARM64; desktop development requires the corresponding dependencies.

Development and integration target **`RC2027` / `origin/RC2027`**. Precision foothold control and its `qr_*` packages have been removed. RL training, policies, and deployment belong to the separate `himloco_custom_dog` repository. The November 15 simulation showcase and November 16 delay comparison used earlier gait settings.

[Offline tuning and bag analysis](docs/closed-loop-tuning.md#english) compare the same C++ controller in Gazebo and MuJoCo. Experiments never write back to hardware defaults.

## Current configuration

The sources of truth are [controllers.yaml](src/custom_dog_control/config/controllers.yaml), [task.info](src/custom_dog_control/config/nmpc/task.info), and their launch files.

| Item | Default / meaning |
| --- | --- |
| Main control / WBC and NMPC on Fortress and hardware | 250 Hz / 50 Hz, with two NMPC solver threads |
| Desktop Run Dog | 250 Hz main control / WBC, 50 Hz NMPC, RViz off; explicit arguments override these defaults |
| Trot | Standing Trot timing by default. Each 0.60 s cycle gives each leg 350 ms of stance and 250 ms of swing (58.3% duty factor), with 50 ms of four-foot support at each exchange. |
| Planned swing clearance | 0.10 m at 40% of swing. NMPC plans horizontal motion. Scheduled vertical speed at touchdown is zero. Swings shorter than 0.15 s scale down. Actual clearance requires measurement. |
| Nominal height | 0.32 m from ground to the `base` origin, not underside clearance |
| PD stand-up / settling | Hip/thigh/calf Kp is 200/200/200 N·m/rad on hardware and 66/66/99 N·m/rad in simulation. Kd is 1.2 N·m·s/rad. |
| MPC_STANCE / TROT joint PD | Hip/thigh/calf Kp is 38.4/38.4/57.6 N·m/rad on hardware and in simulation. Kd is 2.2 N·m·s/rad. |
| WBC task-space PD | Swing 500/45; base height 80/15; yaw/pitch/roll Kp = 150/100/100, Kd = 30/20/20 |
| WBC task residual multipliers | Swing 100, base acceleration 1. Both hardware and simulation use 0.40 for vertical force and 0.01 for tangential force. |
| Main NMPC weights | Normalized forward linear momentum `Q(0,0)=100`, height `Q(8,8)=2000`, pitch `Q(10,10)=1600`, roll `Q(11,11)=900`. See the task file for full Q/R |
| Gamepad limits | The stick commands ±1.0 m/s fore-aft, ±0.8 m/s laterally and ±3.1415 rad/s in yaw. On hardware with Trot armed, pushing past the deadband with both translation axes below 0.03 m/s and no yaw requests stepping in place. Centering the sticks allows parking. |
| Model / transmission | 15.15 kg; internal motor ratio 6.33, total calf ratio 12.66; nominal joint torque limits 23.7/23.7/45 N·m |
| Simulation stress defaults | 100 Hz IMU; 5 ms additional command delay; equal added calf Coulomb friction 0.45 N·m and viscous coefficient 0.0175 N·m·s/rad; zero added hip/thigh friction |

The 250 Hz main loop has a 4 ms budget. Board timing tests still show occasional deadline misses. The simulation adds 5 ms on top of one outer-loop cycle and the physics-step phase. Neither delay nor friction has been identified on the robot. The default Fortress profile uses a 5 ms planned-contact confidence delay and a 10 ms ramp; a custom `controllers_file` preserves its values unless explicitly overridden. Attitude prediction defaults to disabled in simulation and hardware; optional rolling-foot estimation defaults to radius 0.

Other retained defaults are a joint velocity-reference slew limit of 400 rad/s², nominal-height acceleration correction capped at 2.5 m/s² on hardware and 2.0 m/s² in simulation, and a cross-track reference position error cap of 0.04 m. The base task uses the joint accelerations solved by the WBC QP. During each 50 ms overlap, normal-force caps open on the incoming legs over the first 40 ms and tighten on the outgoing legs over the last 40 ms. WBC redistributes vertical load within the remaining capacity. Windowed torque budgeting, fixed-total-torque execution and nominal joint references remain disabled.

## Algorithm and model

The chain is IMU/joint feedback → kinematic state estimation → NMPC state/input policy → Weighted WBC → `q_des, dq_des, tau_ff, Kp, Kd` → motor-side FF + PD.

NMPC plans centroidal momentum, base/joint states, contact forces, and joint velocities. WBC uses current feedback and the contact schedule to optimize tasks subject to rigid-body dynamics, stance-foot, friction-cone, joint, and torque constraints. The default host boundary evaluates `abs(tau_ff)+Kp*abs(q_des-q)+Kd*abs(dq_des-dq)` at the current sample and scales FF and both gains together. This does not guarantee the total request stays within limits during delayed execution or between host samples.

The robot has IMU and joint feedback, without foot contact sensors. Scheduled/estimated contacts, NMPC forces, and simulation effort are not measured sole forces. The physical meaning and calibration of hardware SDK torque feedback remain unverified.

The local [custom_dog_description](src/custom_dog_description/README_EN.md) contains three URDFs, 17 STL assets, and provenance. No neighboring RL repository or old model underlay is required. Total mass includes a 1.30084 kg battery correction; missing battery dimensions leave its intrinsic inertia as a point-mass approximation. See the [controller guide](src/custom_dog_control/README.md) and [architecture](docs/architecture.md).

## Build and simulate

Run from the repository root. Prepare OCS2, the SDK, and system dependencies using [setup.md](docs/setup.md); pinned sources are listed in [dependencies.lock.yaml](src/custom_dog_control/config/dependencies.lock.yaml).

```bash
# Build only: no nodes or motor ports are opened. Requires a configured Unitree SDK.
src/custom_dog_control/scripts/build_real.sh

# Inspect hardware launch arguments without starting control.
src/custom_dog_control/scripts/run_real.sh --show-args

# Native Gazebo Fortress with GUI; omit gui:=true for the default headless mode.
src/custom_dog_control/scripts/run_fortress.sh gui:=true
```

Default Fortress uses motor-side PD, disables ground-truth feedback, and applies the stress settings above. Truth is reserved for independent evaluation. Initial CppAD generation can take several minutes; wait for `CppAD models ready` and controller activation. The `.cache/cppad` cache is separated by model, configuration, and ABI fingerprints.

While simulation is running, use a second terminal with matching `ROS_DOMAIN_ID` and `IGN_PARTITION` for the low-speed check. Only one command-producing test may control the instance:

```bash
source src/custom_dog_control/scripts/env.sh
python3 src/custom_dog_control/scripts/simulation_fortress_test.py \
  --output log/fortress-check.json
```

This script requests simulated stand-up, forward motion, stop, and resume; keep its ROS domain isolated from hardware. Speed sweeps can select commands within the shared limits. Overrides, speed sweeps, and historical Gazebo Classic entries are documented in the [controller README](src/custom_dog_control/README.md).

## Latest evidence and limitations

On 2026-11-16, the default extra delay and matching planned-contact confidence delay were reduced to 5 ms. A new 20 ms baseline used the same sources, libraries and input profiles. Both completed sequential 20-second forward phases at 0.5 and 1.0 m/s, then 30 seconds standing, without recorded nominal torque excursions. At 1 m/s, 5 ms reduced roll peak-to-peak to 2.08° (20 ms: 4.48°) and body-frame swing-foot FK error RMS to 6.52 mm (13.60 mm), but mean height rose to 0.3461 m. Height oscillation increased at 0.5 m/s, so improvement is not universal. See the [5/20 ms comparison](docs/validation/delay5-comparison-20261116.json). Each condition has one sequential trial, without repeatability acceptance.

The **2026-11-15 visual showcase** used one fresh world, sequentially running forward at 0.5 and 1.0 m/s for 20 seconds each, followed by a 30-second stance. These are not independent fresh-world repetitions per speed. Source, library, and input fingerprints remained unchanged during recording; hardware IO was disabled.

| Metric | Target 0.5 m/s | Target 1.0 m/s |
| --- | --- | --- |
| Actual body forward speed, final 2-second mean | 0.519 m/s | 0.961 m/s |
| Actual height, phase seconds 6–20 mean | 0.33479 m | 0.33512 m |
| Roll / pitch peak-to-peak, phase seconds 6–20 | 1.65° / 1.63° | 4.24° / 2.61° |
| Height peak-to-peak, phase seconds 6–20 | 5.04 mm | 10.70 mm |
| Lateral displacement over 20 seconds, initial-heading frame | 0.0156 m | 0.1264 m |
| Peak delayed FF + PD torque request | 15.534 N·m, RR thigh | 24.119 N·m, FL thigh |

Both scripted checks passed without FAULT, and final stance height was 0.340062–0.340090 m. However, **one 1.0 m/s joint sample exceeded the 23.7 N·m nominal limit, failing the stricter total-torque budget** while remaining below the 26.07 N·m protection threshold. Torque here is a simulation request, not measured motor output. Roll oscillates mainly at 2.5 Hz; height/pitch mainly at 5 Hz. Body smoothness remains inadequate, and matching gait frequencies do not independently prove causation. Methods, metrics, and raw-file fingerprints are in the [showcase summary](docs/validation/simulation-showcase-20261115.json).

In the preceding 16 independent-world weight/PD/rolling-estimator cases, 14 ±1 m/s cases failed lateral-drift checks and three candidates exceeded nominal torque limits. No new weights or PD were adopted; rolling compensation also failed to improve the overall result and remains disabled. See the [comparison evidence](docs/validation/wbc-weight-rolling-20261115.json). One successful showcase does not supersede those failures or establish all-direction, terrain, repeatability, onboard deadline, or hardware locomotion acceptance.

The delay comparison and showcase above used the historical 1000/50 Hz configuration. Results at 500/50 Hz, 250/20 Hz or older gains and heights also apply to their respective test profiles. See the [execution-boundary audit](docs/validation/execution-budget-consistency-20261115.md), [historical baselines](docs/validation-baselines.md), and [validation reports](docs/validation/).

## Hardware entry and logs

At startup, desktop Run Dog selects a readable Xbox-compatible controller if present. Otherwise it serves DogPad at `https://192.168.78.1:8443/` on the Dog hotspot. Both paths enable startup alignment by default. The input source stays fixed for the session. See the [iPhone BLE/LAN backup pad](src/custom_dog_control/phone/README.md#english) for enrollment and offline input checks. Select `joy_source:=phone` at hardware launch or `phone_gamepad:=true` with a separate bridge in Fortress. Phone mode listens only to `/phone_joy`. Reconnect centered and re-enable explicitly. The pad shows a static URDF pose, live estimated speeds and optional robot battery charge. Hold the upper-right 标定 button for one second to request calibration. Logs shows the first fault and later warnings. Motor communication faults highlight affected links in red.

The current hardware-check scope is zero-torque, zero-gain communication and IMU inspection. Builds, offline solves, PTY tests, and communication success do not establish loaded-motion acceptance. Historical user stand-up/stance logs do not formally validate the current profile; see the [hardware guide](docs/hardware.md).

Optimization checks found equivalent WBC hot/cold results without a substantial speedup. A CPU-layout candidate measured about 2.06–2.19 ms loop P99 but still had stale policies and was not deployed. NMPC node-stage profiling and a 500 Hz IO-only check are included in the [optimization evidence](docs/validation/control-optimization-20261116.json).

Two operator standing attempts on November 16 faulted on stale policies about 1.585/0.140 seconds after entering MPC_STANCE, before completing the initial handoff or entering Trot. The controller now retains the triggering timing snapshot. Hardware now defaults to 250/50 Hz. The policy age limit is 40 ms from adoption, and a single invalid WBC solve during MPC stance or Trot triggers FAULT. Sustained standing still needs validation. See the [standing fault procedure](docs/hardware.md#2026-11-16站立交接策略超时与处理入口).

The desktop **Run Dog** entry invokes the controller package's `scripts/run_dog.sh`. It defaults to 250/50 Hz with Trot stop recovery enabled, RViz off, and approximately 0.9 seconds of startup alignment. Explicit arguments override these defaults. Alignment can produce nonzero torque before START. Use the dedicated probe for zero-output communication checks. Direct `run_real.sh` defaults to alignment, Trot stop recovery, and RViz disabled. The hardware guide describes the confirmation settings.

| Existing gamepad operation | Behavior |
| --- | --- |
| START | Capture encoder offsets while passive; if alignment is enabled, wait for completion and press START anew; no automatic stand-up |
| LT+A / LT+X | Request stand-up/stance after calibration; enable walking from stance, still requiring valid velocity input |
| LT+B | On hardware, park, return to the START pose under PD, then release. In FAULT, acknowledge only. |
| LT+Y | Immediate software emergency stop. Latches FAULT and takes priority over LT+B. |
| Left stick vertical / horizontal | Forward, reverse or strafe |
| Right stick horizontal | Turn left or right |

Hardware launches record approximately 10 Hz diagnostics to `control-diagnostics.jsonl` beside `launch.log` in the current ROS log directory. Each segment is capped at 16 MiB, retaining the initial segment and latest three subsequent segments. Set `record_diagnostics:=false` to disable. Logged controller requests may differ from final motor packets.

Timing percentiles cover the latest 512 control samples. `io_period_ms` measures a complete host SDK exchange. Hardware also records host timestamps and final SDK packets in `cycle-trace/` each control cycle by default. This can reveal phase transitions and peaks in requested torque that the 10 Hz diagnostics can miss. [Recording and offline analysis](src/custom_dog_control/README.md#日志辨识与测试)

## System identification for control

### What the existing data establish

| Source | Result | Use and limits |
| --- | --- | --- |
| Mass and transmission | The robot weighs 15.15 kg. The bare CAD model weighs 13.84916 kg. The model assigns the 1.30084 kg difference to the battery in the trunk. The hip and thigh ratios are 6.33. The extra 2:1 calf stage brings its total ratio to 12.66. | The gravity model and joint-to-motor conversions use these values. The battery is modeled as a point mass. Physical center of mass and individual foot loads still need measurement. [Battery model](docs/battery-model-validation-20261102.md) · [Transmission mapping](docs/legacy-calibration-compatibility-20261102.md) |
| Board scheduling and motor communication | In two 30 s zero-output runs at 250/50 Hz on November 16, the board accepted new policies at **35.63 and 37.23 Hz**. Full-cycle P99 was **3.65 and 3.59 ms**, respectively. Per-motor P99 from staging the command on the host to starting the next SDK call ranged from **2.56 to 3.11 ms**. In the earlier 1000 Hz test, four-leg IO alone took 1.77 ms P99 and the full cycle with isolated control took 3.05 ms P99. | Compare with the 4 ms main-loop budget when investigating deadline misses and stale policies. The probe used real serial IO, zero motor commands and synthetic stance observations. It timed host events. Drive application and mechanical response remain unmeasured. [Frequency trials](docs/validation/control-frequency-candidates-20261116.json) · [Timing records](docs/validation/timing-identification-20261116.json) |
| [December 25 hardware recordings and replay](docs/rosbag-validation-20261225.md) | Raw IMU arrived at 400 Hz with 200 Hz attitude updates. In the older gait the best calf position offset was 8 ms and velocity offsets were 12–16 ms. The first fault showed a missed right rear hip deadline. | Replay quiet IMU residuals and compare tracking. Closed-loop offsets also include dynamics and filtering. |
| Earlier IMU and attitude frames | The IMU and AHRS produced 3,035 and 3,036 frames, respectively, with a mean device-side interval of about 10 ms (100 Hz). P99 from host read to use by the isolated estimator was **10.02 and 10.96 ms**, respectively. | These measurements establish the update cadence and age on the host. Device and host clocks were unsynchronized. Internal attitude-filter delay remains unknown. [IMU timing](docs/validation/timing-identification-20261116.json) |
| Historical hardware stand-up | Near the end of one November 10 run with older settings, the largest joint error per leg relative to the **final fixed target** was **0.158/0.135/0.317/0.383 rad** in FR/FL/RR/RL order. Estimated pitch was about −8.2°. | The larger rear-leg errors warrant checks of mechanical zero and tracking under load. This run cannot separate offsets, load, friction and output scaling. A hardware cycle trace of the reported Trot problem is still missing. [Stand-up record](docs/hardware.md) |

**Simulation sensitivity.** In the historical 1000/50 Hz comparison, both extra command delay and the delay before trusting planned contact changed from 20 to 5 ms. At a 1 m/s command, body-frame swing-foot kinematic tracking RMS fell from **13.60 to 6.52 mm**. Each setting used one world and both delays changed together. The current Fortress values of 5 ms, calf Coulomb friction **0.45 N·m** and viscous coefficient **0.0175 N·m·s/rad** are simulation assumptions pending hardware identification. [Delay and foot tracking comparison](docs/validation/delay5-comparison-20261116.json)

On November 23, offline analysis of those runs measured the phase between target and observed calf angles at the **2.5 Hz gait fundamental**. In the held-out interval from 12 to 20 s at a 1 m/s command, the phase difference expressed as a lag spanned **3.09–3.52 ms** across the four calves with the 5 ms setting and **7.53–9.92 ms** with 20 ms. This measures closed-loop tracking at one frequency, including PD, feedforward and contact dynamics. The local `log/analysis/speed-and-id-20261123-*/` directory contains the per-leg `dog_existing_phase_gain.json`, plus `results.json` and six separate 250/50 Hz simulation bags for comparison with simulated body motion. Raw logs are kept locally.

### Further measurements ranked by expected benefit

For a robot that stands but makes little forward progress in Trot, the ranking considers diagnostic value, collection effort and which control decisions the result can inform. Saved recordings can be analyzed offline.

| Priority | Measurement and output | Control decision |
| --- | --- | --- |
| 1 · Trot contact timing and joint tracking | From one operator-recorded run, align planned support, final SDK commands and joint feedback per leg. Measure swing/stance tracking error, effective closed-loop lag and FF + PD request scaling. Add synchronized video with a ground scale to measure touchdown offset (ms), stance slip (mm) and independent body speed. | If the reference jumps at a transition, inspect the NMPC-to-WBC joint targets. Compare joint PD when the reference is continuous and torque headroom remains. Consistently late touchdown warrants testing the estimator's contact-trust delay and ramp. Both settings currently apply to all four legs. [Cycle trace analyzer](tools/analyze_cycle_trace.py) |
| 2 · Joint zero and calf backlash | With a fixture or external angle gauge, repeatedly approach several known poses from both directions. Compare the encoder-derived angle with the joint output angle to measure fixed offset, repeatability and reversal backlash in degrees. | Correct the START reference or mechanical alignment, then recheck the four foot heights. A direction-dependent error points to gear or linkage play. This check can use unloaded legs and zero motor output. [Calibration and coordinate mapping](docs/legacy-calibration-compatibility-20261102.md) |
| 3 · Output torque calibration and calf friction | Use a known load and lever arm to verify joint-side torque sign and scale. Confirm the shaft and current convention of 0.63895 N·m/A. With gravity and fixture load removed, record repeated bench sweeps at two or more steady speeds in each direction. Fit Coulomb friction Fc (N·m) and viscous coefficient B (N·m·s/rad) per calf. Report held-out errors and residuals by direction. | Enter the four sets of coefficients in the simulator's per-joint friction settings. If they reproduce the observed differences, evaluate bounded friction feedforward within the total torque budget. The fitter covers moving friction. Breakaway torque requires a separate test, and normal walking bags lack calibrated joint output torque. [Calf friction fitter](tools/fit_calf_friction.py) |
| 4 · Actuator delay and response | On a separate bench, align small steps or a frequency sweep in the final command with synchronized output-shaft angle or speed. Record load and gains to estimate closed-loop response time, bandwidth and leg-to-leg spread. Separating drive delay also requires synchronized command-application or current-response measurements. | Use matching input and output signals to calibrate additional simulation delay and actuator response. Then compare PD damping and torque margin under delay. Adding the entire measured lag would double-count the outer-loop cycle and physics-step timing already modeled. [Simulation actuator settings](src/custom_dog_control/README.md) |
| 5 · Body load distribution | If the front remains higher than the rear after correcting leg geometry, use four scales simultaneously on level ground. Record foot positions and repeat the placement to estimate static foot loads and the horizontal center of mass. | Update payload placement in the URDF, then compare NMPC support-force distribution and WBC pitch tracking. Level static weighing constrains the horizontal projection. Center-of-mass height and rotational inertia require other experiments. [Current mass model](docs/battery-model-validation-20261102.md) |

**Using a recording.** Start with the rosbag or `control-diagnostics.jsonl` for modes, joint errors and the first recorded FAULT. To examine a single gait transition, keep the matching `cycle-trace/`, resolved `real-controllers.yaml` and synchronized video. Repeat baseline and candidate runs at the same command, payload and surface. Compare **independent body speed and height variation, per-leg foot tracking error, and peak and scaling of the total requested torque**. Actual output torque requires independent calibration. [Recording analyzer](tools/analyze_control_recording.py) · [Offline workflow](src/custom_dog_control/README.md#日志辨识与测试)

## Packages, dependencies, and checks

See the [source-package index](src/README_EN.md) and [external workspace guide](external/README.md). `src/unitree_guide` is historical reference excluded by `COLCON_IGNORE`; the active motor interface is [IOSDK.cpp](src/custom_dog_control/src/hardware/IOSDK.cpp). Pinned upstream sources retain their authorship and licenses. Generated dependency workspaces, build products, and bulk logs are excluded from commits.

```bash
source src/custom_dog_control/scripts/env.sh
colcon test --packages-select custom_dog_control custom_dog_description \
  --event-handlers console_direct+
colcon test-result --verbose
```

The latest recorded algorithm regression passed 26 CTest groups as documented in the reports above; that does not mean this documentation update reran them. Open work includes delayed total-torque budgeting, body smoothness, foot/velocity tracking, transmission and torque calibration, onboard deadlines, and hardware locomotion acceptance.
