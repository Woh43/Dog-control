# custom_dog_control

[中文](#中文) | [English](#english)

## 中文

ROS 2 Humble 四足模型式 NMPC＋WBC 控制包。真机与 Gazebo 复用控制核心，分别连接 Unitree SDK 和仿真硬件接口。当前维护基础速度控制，不加载 RL 策略；精准落足及 `qr_*` 运行时已移除。开发与合并目标为 `RC2027`。

15.15 kg 完整模型由同一工作区的 [custom_dog_description](../custom_dog_description/README.md) 提供。入口检查源与安装 URDF 一致，不依赖相邻 RL 工程或旧 `external/model_ws`。工作区依赖安装见[总 README](../../README.md)，真机状态与证据见[硬件说明](../../docs/hardware.md)。

[承重、柔顺性与倒车恢复试验](#2026-12-22-承重柔顺性与倒车恢复试验) · [复现实验](#复现实验)

### 当前公共配置

参数以 [controllers.yaml](config/controllers.yaml)、[task.info](config/nmpc/task.info) 和 [Fortress 启动文件](launch/fortress.launch.py) 为准。频率是配置目标，桌面仿真不证明板载实时期限。

| 项目 | 默认值与含义 |
| --- | --- |
| 主控／状态估计／WBC | 250 Hz（Fortress、直接真机入口和桌面 Run Dog） |
| NMPC | 50 Hz，运行时求解线程数 2，预测时域 1.0 s |
| Trot | 默认采用 Standing Trot 时序，周期 0.60 s，每腿支撑 350 ms、摆动 250 ms，支撑占空比约 58.3%。每次换腿有 50 ms 四足支撑 |
| 摆足 | 规划抬脚 0.10 m，触地端点竖直速度 0 m/s。短于 0.15 s 的摆动按时长缩放。实际净空和触地速度仍需验证 |
| 站姿 | 地面到 `base` 原点 0.32 m；名义髋角 0 rad，左右足心间距约 0.2787 m |
| PD 起身／起身稳定 | 髋／大腿／小腿 Kp **66／66／99**，Kd 均为 **1.2**；可能受预算缩放 |
| MPC_STANCE／TROT 关节 PD | 髋／大腿／小腿 Kp **38.4／38.4／57.6**，Kd 均为 **2.2**；可能受预算缩放 |
| 手柄速度 | 手柄前后 ±1.0 m/s，左右 ±0.8 m/s，偏航 ±3.1415 rad/s。真机 Trot 使能后，轻推超过死区、两轴均低于 0.03 m/s 且无转向时原地踏步，回中减速停车 |
| 速度变化率限制 | 平移 0.40 m/s²，倒车 0.24 m/s²，偏航 2.0 rad/s² |
| 手柄减速 | 直线倒车收至零 1.30 m/s²，其余平移 0.65 m/s²，偏航 2.0 rad/s²，从最近提交给 NMPC 的速度参考减速 |
| Trot 启停滞回 | 平移单轴进入 0.020 m/s，退出真机 0.015 m/s、仿真 0.010 m/s。偏航 0.05／0.025 rad/s；仍需驻留和新策略确认 |
| 关节目标速度变化率限制 | 400 rad/s²；用于 WBC 和电机 `dq_des` |
| 名义高度加速度修正 | 真机上限 2.5 m/s²，仿真上限 2.0 m/s² |
| 横向参考位置误差记忆 | 上限 0.04 m，定义在估计坐标系，不保证真实横漂小于 4 cm |
| 球足滚动估计 | `estimator_rolling_foot_radius_m=0`，默认关闭 |
| 姿态前推 | `imu_orientation_prediction_max_s=0`，默认保持最新 AHRS 姿态 |
| 实验执行模式 | 延迟窗口预算、主机总力矩输出和名义关节参考默认关闭 |

起身 PD 的位置目标直接使用表中的名义站姿角。纯 PD 在承重时通过位置误差产生支撑力矩，因此实际站高可能低于名义高度。PASSIVE、CALIBRATION、FAULT 不使用上表主动阶段高增益保持。

真机的髋／大腿／小腿关节 Kp 在起身和起身稳定阶段为 200／200／200，在 MPC_STANCE 和 TROT 为 38.4／38.4／57.6。实际下发增益受采样力矩预算约束。[真机配置](config/real_controller.yaml)

手柄速度范围取自上游 [legged_control 的 joy.yaml](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_controllers/config/joy.yaml#L6-L16)。保留本机轴顺序、LT 组合键和 8% 死区。死区外先按剩余行程线性换算，再逐轴应用 `joystick_min_forward_m_s`、`joystick_min_reverse_m_s`、`joystick_min_lateral_m_s`。真机前后推到全行程的 10.76%、左右推到 11.45% 时达到 0.03 m/s。Fortress 保留 0.20 m/s 门槛，前后和左右分别对应 26.4% 和 31% 的行程。全行程 54% 对应纵向 0.50 m/s 或横向 0.40 m/s。

- 任一平移轴低于相应门槛时该分量归零。若平移手柄偏出死区、两轴均低于门槛且无转向，已使能的 Trot 以零速参考原地踏步。按 `joy_step_in_place_requested`、`submitted_vx_mps`、`submitted_vy_mps` 和 `policy_mode` 核对请求与实际模式。
- 全部回中后，有效的 `/cmd_vel` 可以接管，否则减速停车。手柄超时不会保持踏步。自动停车保留 Trot 使能，明确请求站立会撤销使能。保护制动优先。
- `joystick_limit_*` 与 `velocity_limit_*` 分别设置手柄和 `/cmd_vel` 范围。后者前进 3.0、后退 1.0、横移 ±0.3 m/s、偏航 ±3.0 rad/s，不使用手柄门槛。前进和侧移加速度 0.40 m/s²，倒车加速度 0.24 m/s²，转向加速度 2.0 rad/s²。平移与转向的常规减速度为 0.65 m/s² 与 2.0 rad/s²。直线倒车收至零使用 `joystick_reverse_stop_deceleration=1.30` m/s²，设为 0 可沿用常规减速度。换向、减速、组合转向、跟踪限制和保护都可以使最终参考低于平移门槛。

10 Hz 诊断记录 Joy 发布、接收和使用的时间关系，以及步态驻留、请求和策略确认时间。

NMPC 的主要 Q 对角项为：归一化线动量 100／20／100、角动量 10／30／30、位置 xyz 1000／1000／**2000**、欧拉姿态 yaw／pitch／roll 100／300／300；每条腿关节位置 20／5／2.5。`task.info` 的 R 模板整体缩放为 `1e-3`，12 个足端力项填 1，12 个关节速度项填 5000；不要将这些模板系数当作关节 PD 或直接的电机力矩惩罚。

| WBC 项目 | 默认值 |
| --- | --- |
| 摆足任务 PD | Kp 500，Kd 45 |
| 机身位置 PD，xyz | Kp 0／0／80，Kd 15／15／15 |
| 机身姿态 PD，yaw／pitch／roll | Kp 150／100／100，Kd 30／20／20 |
| 任务权重：摆足／机身／接触力／关节限位松弛 | 100／**1**／竖向 0.40、切向 0.01（真机与仿真相同）／100 |
| 足地摩擦锥系数 | 0.5，与小腿传动摩擦是不同参数 |
| 关节名义力矩上限，髋／大腿／小腿 | 23.7／23.7／45 N·m |

WBC 先用权重乘任务残差，再计算平方代价。参数 `wbc_contact_normal_force_weight` 仅设置支撑足的竖向力跟踪权重，取 `-1` 时继承任务文件的 `weight.contactForce`。接触力上限和关节力矩上限分别由约束指定。任务空间 PD 生成期望加速度，电机关节 PD 作用于关节位置和速度误差。

### 横移和制动

桌面 Run Dog 启动时优先选择 Xbox 兼容手柄，否则使用 `https://192.168.78.1:8443/`。两种模式都默认开启预对位，运行中不自动切换。手机输入见 [iPhone 双摇杆手柄](phone/README.md)。真机 `joy_source:=phone` 与实体手柄互斥，Fortress 可用 `phone_gamepad:=true`。可选择蓝牙、局域网或双通道，页面显示原始 URDF 静态站姿、实时估计速度和控制模式。双摇杆固定为 100% 量程，按推杆幅度连续输入。若整机 BMS 提供有效的 `/battery_state`，左下角显示电量，否则留空。趴姿下长按右上角「标定」1 s 可请求标定。左上角 Logs 可查阅中文故障原因，通信异常的关节在模型上标红。此时控制器仅订阅 `/phone_joy`，不再回退到 `/cmd_vel`。手机链路中断需要重新回中和使能。手机模式的 Joy 超时为 0.20 s，物理手柄默认 0.30 s。

平地扫速脚本在每段 `rear_geometry` 和每次停车的 `release_to_end_of_hold.rear_geometry` 中分别记录后髋最低高度及两后膝最小估计净空。里程计姿态与关节反馈按仿真时间配对，膝壳用膝轴下方 22 mm 估算。净空到达或低于零、配对数据间断超过 50 ms 都会使该段验证失败。模型没有大腿和小腿碰撞体，此指标不能证明实机无接触。

- 从站立发起以横移为主的 Trot 时，左移首个支撑对角为 FR＋RL，右移为 FL＋RR。已有计划中的下一组对角优先。原地踏步中切换方向不重排步态，水平落点仍由 NMPC 决定。
- NMPC 对俯仰和横滚的权重分别为 `Q(10,10)=1600`、`Q(11,11)=900`。WBC 在同一对角稳定承重时用 `wbc_support_torque_continuity_weight=2.0` 惩罚支撑关节前馈力矩相对上一拍的变化。接触切换和卸载阶段不沿用旧支撑的惩罚。在电机侧 PD 且预测窗口关闭的 Trot 中，`trot_thigh_torque_reserve_nm=3.0` 将四个大腿的采样预算从 23.7 降至 20.7 N·m。若前馈、P 和 D 三项绝对值之和超过预算，则同比缩放这三项，保持关节位置与速度目标。预留量设为 0 可关闭。执行侧 FF＋PD 仍可能超过名义力矩，必须分开看 `over_nominal` 与 `over_guard`。
- 在隔离的 Fortress 仿真中，用 `simulation_speed_sweep_test.py` 的 `--direction both` 和 `--direction negative-first` 对照左右顺序。停车阶段报告 `release_to_end_of_hold` 从回中覆盖到站立保持结束，分别记录首次收到站立诊断的耗时、最大后移、净位移、最低高度和姿态峰值。诊断确认可能晚于控制器实际切换。

### 算法与执行边界

```mermaid
flowchart LR
    input[IMU + 关节反馈] --> estimate[运动学状态估计]
    operator[手柄 / cmd_vel] --> reference[速度与位姿参考]
    estimate --> reference
    reference --> nmpc[50 Hz OCS2 SQP NMPC]
    nmpc --> policy[MRT 策略评估]
    policy --> wbc[Weighted WBC · 主控频率]
    estimate --> wbc
    wbc --> output[状态机交接与采样时预算]
    output --> hardware[电机侧 FF + PD]
```

NMPC 状态为 24 维：归一化质心动量 6 维、基座位置与姿态 6 维、关节位置 12 维。输入为 24 维：四足力 12 维、关节速度 12 维。NMPC 在计划接触相位下优化质心运动与运动学轨迹，输出带时间的状态／输入策略，不直接输出电机力矩。

当前 OCS2 SQP 将动力学、代价和等式传入 HPIPM 子问题。默认启用 `mpc_use_friction_cone_cost`，把每个支撑脚的摩擦锥作为松弛障碍代价纳入 SQP。系数 0.5，`mu=0.1`，`delta=0.25`。在控制器 YAML 中设为 `false` 可对照原普通不等式路径，该路径在此版本 SQP 中只统计违反量。

软代价仍可能产生负法向力。保留原始策略记录，启用软代价时在 WBC 前按当前支撑脚、法向力上下限和 WBC 摩擦棱锥投影参考。WBC 的硬约束和力矩保护独立生效。定位承重偏差时应逐脚比较 NMPC 名义力、反馈后力、WBC 参考和 QP 解。

WBC 读入当前状态、NMPC 评估状态／输入和接触模式，用 qpOASES 解加权最小二乘 QP。物理决策量为广义加速度、四足力及 12 个关节前馈力矩，另有关节限位松弛量。约束包含全身动力学、力矩边界、支撑足零加速度、摆动足零接触力、足地摩擦锥及带松弛的预测关节限位；软任务跟踪摆足、机身加速度、接触力和限位松弛。

真机 Standing Trot 默认根据名义足位和运动状态计算 Raibert 落点，平滑生成摆动足水平轨迹。WBC 和电机 PD 共用修正后的关节参考 `q_des`／`dq_des`，速度参考保留变化率限制。Fortress 默认沿用 NMPC 水平参考。真机配置启用 `wbc_stance_reference_smoothing`，在稳定四足 `MPC_STANCE` 使用同一对限变化率的关节 `q_des`／`dq_des`。位置由速度积分，关节安全范围优先。短暂的 Trot 四足重叠不触发站立整形。

输出保留五分量 `q_des、dq_des、tau_ff、kp、kd`，电机侧请求为：

```text
tau_request = tau_ff + kp*(q_des-q) + kd*(dq_des-dq)
```

发送前以当前反馈检查 `abs(tau_ff)+kp*abs(q_des-q)+kd*abs(dq_des-dq)`，超出预算时同比缩小 FF、Kp、Kd，保留位置／速度目标。WBC 约束求解中的前馈力矩。发包预算约束当前采样对应的总请求，延迟执行时的总请求还取决于关节状态变化。真机默认关闭 `fault_on_effort_limit`，将物理含义尚未标定的 SDK effort 幅值用于诊断。仿真默认按名义值的 1.1 倍检查 effort，髋／大腿阈值为 26.07 N·m，小腿为 49.5 N·m。

`motor_pd_budget_horizon_s=0`、`motor_pd_nominal_execution_time_s=0`、`host_total_torque_command=false` 和 `wbc_nominal_joint_reference=false` 保持默认。延迟窗口依赖尚未辨识的加速度包络，主机总力矩模式也未通过完整运动回归，不作为推荐方案。失败与限制见[执行预算／参考一致性记录](../../docs/validation/execution-budget-consistency-20261115.md)。

默认每段对角支撑 250 ms，接着四足共同支撑 50 ms（`trot_double_support_s=0.05`）。`wbc_contact_force_ramp_s=0.040` 在重叠期前 40 ms 逐渐放开新腿法向力上限，在后 40 ms 逐渐收紧离地腿上限。两段重合 30 ms。上限约束 QP 的模型力，实际分担比例由求解结果和执行情况决定。

`wbc_limit_trot_contact_reference=true` 将力参考限制到法向力和摩擦约束内。反馈相对名义力的总竖向加速度改变量限制为 2.0 m/s²。`wbc_redistribute_trot_load=true` 按足端力臂和剩余容量补偿竖向缺口。`wbc_use_joint_acceleration_decision=true` 让机身动量率任务直接使用 QP 关节加速度，减少换相时对速度参考差分的敏感性。评估交接时应同时检查进入和离开四足支撑两端的 FF＋PD 请求。逐周期记录中的法向力均为模型量。

`wbc_max_contact_force_feedback_az_mps2` 用同一比例再限制力反馈带来的合计竖向加速度，0 关闭这一限制。`stop_contact_transfer` 在停车时让原对角腿先保持承重，按新脚相对原支撑面的高度、速度逐步接力，并在 WBC 与状态估计中使用该进度。`stop_height_recovery` 在停车后给 WBC 垂直任务独立的限速恢复参考。四足交接完成后，若机身处于高度恢复状态，或静站时俯仰、横滚任一轴偏离水平至少 1° 并持续 300 ms，控制器会结合关节反馈和 IMU 校验支撑几何。通过校验后，控制器固定四足锚点、机身水平位置和航向，向名义高度和水平姿态生成同一组受限关节参考，供 WBC 和电机 PD 共用。两轴均回到 0.5° 以内持续 400 ms 后退出单独的调平请求，独立高度与重心恢复不受影响。调平每轴限速 0.08 rad/s、限加速度 0.30 rad/s²，并按 0.04 rad 的姿态领先量预留刹停距离。前腿分担依据模型中的质心和可行接触力逐步调整。`run_dog.sh` 默认启用该组合及下文的 `posture_recovery` 承重校验，传入 `trot_stop_recovery:=false` 可覆盖。直接 `run_real.sh` 默认关闭该组合。实际启用值记录在 `real-controllers.yaml`，真机运动仍待验收。

### 四足接触估计与录包

估计器在每个有效的计划接触更新中，先用 IMU 前推机身速度，再结合关节角、关节速度和足端运动学，检查每只脚是否符合静止支撑假设。使用本拍卡尔曼校正前的残差，避免用刚施加的零速约束验证自身。没有脚底传感器，无法单凭静止、位置或电机反馈证明已经承重。

在 `/nmpc_wbc_controller/diagnostics` 中先检查 `contact_evidence_valid`。数组顺序均为 FR、FL、RR、RL。`contact_evidence_state` 的编号如下。

| 编号 | 含义 |
| --- | --- |
| 0 | 证据不足或数据无效 |
| 1 | 计划摆动 |
| 2 | 抬脚并下降后，切换支撑前已近地减速，疑似提前接触 |
| 3 | 运动学与支撑假设相容，不能据此确认负载 |
| 4 | 预期支撑时离地偏高或垂向速度异常，疑似未落稳 |
| 5 | 近地且持续有较大切向速度，疑似滑动 |
| 6 | 较静止的脚比其他有负载迹象的脚偏高，且小腿残差持续偏小，疑似卸载 |
| 7 | 停车交接中，等待承重确认 |

`contact_predicted_gap_m` 相对估计器的水平地面假设，和停车时相对原支撑脚的 `stop_contact_gap_m` 基准不同。`contact_residual_vz_mps`、`contact_residual_xy_mps` 是垂直速度残差和水平速度残差的模。`contact_calf_residual_nm` 使用关节侧 effort 减去小腿及固定足端的模型重力矩，未剔除摩擦和动态惯性，仅用于低速辅助判断。它没有独立电流或足底力标定。短时事件可按相邻诊断帧的 `contact_early_events`、`contact_missing_events`、`contact_slip_events` 和 `contact_weak_events` 累计值之差识别，估计器复位后重新计数。

`estimator_contact_velocity_weighting` 仅在另有稳定支撑参考且垂向速度残差超过 0.40 m/s 持续 12 ms，或近地水平速度残差超过 0.60 m/s 持续 20 ms 时，平滑增大该脚的速度观测噪声协方差，倍率见 `contact_velocity_noise_scale`，范围 1–4。关闭时仍保留诊断。高度差和小腿力矩单独都不会改变观测权重。接触估计不授予支撑资格，也不提高接触力上限。坡面、足端滚动、模型误差和多脚一起滑动均可能影响判断。

启用停车交接时，行走及静站期间连续估计局部支撑平面。用同拍可信支撑脚之间的高度差拟合世界系坡度，最多保留 0.45 s、0.35 m 内的脚对，至少需要两个独立方向。仅纳入计划支撑置信度 ≥ 0.95、QP 法向力 > 5 N、小腿残差 > 1.5 N·m、速度残差较小且状态为 3 的脚。疑似卸载、打滑或未落稳会清除该脚关联历史。坡度模长超过 0.15 或拟合残差超过 6 mm 时弃用。停车交接开始时优先采用最近有效坡度，并继续检查两只回落脚。交接期间不使用待验证脚更新平面。

`local_support_plane_slope_xy` 给出坡度，`local_support_plane_gap_m` 给出各脚相对当前可信支撑面的垂直高度，正值表示高于平面。证据不足时返回 `null`。某脚接近平面只能说明几何相容，仍需检查负载和滑动。

### Fortress 仿真与复现

已安装工作区及依赖后，在仓库根目录启动：

```bash
src/custom_dog_control/scripts/run_fortress.sh gui:=true
```

该入口只选择仿真插件，不启动串口、真实 IMU 或 Unitree 硬件插件。Fortress 不自动打开键盘节点；在另一个终端、相同 `ROS_DOMAIN_ID` 下运行：

```bash
source src/custom_dog_control/scripts/env.sh
ros2 run custom_dog_control keyboard_teleop.py
```

默认现代布局：`3` 请求起身，完成后 `4` 使能 Trot；`W/S` 调前后、`A/D` 调侧向、`J/L` 调偏航，空格或 `X` 归零，`Esc` 软件急停。命令是增量保持，归零后保持 MPC_STANCE，不原地踏步。只运行一个命令来源；上述键盘示例对应默认 `legacy_joy_layout:=false`。

需要重新构建时，下面命令只构建仿真版本，完成后单独启动 Fortress：

```bash
CUSTOM_DOG_BUILD_ONLY=1 src/custom_dog_control/scripts/build_simulation.sh
```

`build_simulation.sh` 未设 `CUSTOM_DOG_BUILD_ONLY=1` 时会在构建后启动 Gazebo Classic；`run_simulation.sh`、`test_simulation.sh` 也走 Classic，不能把其结果标为 Fortress 电机侧 PD 结果。

运行速度扫描时，测试与仿真使用同一专用 ROS domain，并关闭其他速度输入。以下命令在公共限速范围内测试前进。自定义控制器或优化配置可分别通过 `controllers_file` 和 `task_file` 加载。

```bash
source src/custom_dog_control/scripts/env.sh
python3 src/custom_dog_control/scripts/simulation_speed_sweep_test.py \
  --axis x --direction positive --vx-levels 0.5,1.0 \
  --phase-duration 20 --soak-duration 30 --max-horizontal-speed 2.0 \
  --output log/forward-speed-sweep.json
```

单独验证轻推踏步、回中停车、倒车和免重新使能的再起步时，在新启动且处于 PASSIVE 的独立 Fortress 中使用 `legacy_joy_layout:=true`。在同一 ROS 域另开终端运行

```bash
source src/custom_dog_control/scripts/env.sh
python3 src/custom_dog_control/scripts/simulation_fortress_test.py \
  --legacy-joy --check-step-in-place --speed=-0.30 --walk-duration 5 --resume-duration 4 \
  --max-horizontal-speed 0.80 --min-height 0.28 --max-height 0.36 --max-tilt 0.25 \
  --output log/step-reverse-resume.json
```

上述脚本会检查仿真时钟、仿真硬件诊断和独立真值，再自动请求仿真起身／运动；不能用于真机，也不会代为放开控制器限速。完整复现还应保留 profile、有效启动参数、task、模型／库指纹、记录器频率和脚本门限；上面的简短命令不等同于下面展示的完整验收配置。

### IMU、延迟和摩擦假设

Fortress 默认 `actuator_model:=motor_pd`，每个 1 ms 物理步根据当前关节反馈执行电机侧 PD；延迟的是整包五分量指令。

| 仿真参数 | 默认值 |
| --- | --- |
| `simulation_imu_rate_hz` | 100 Hz |
| `simulation_command_delay_s` | **额外 0.005 s**，原有外环一周期和物理步相位另计 |
| `simulation_coulomb_friction` | 髋／大腿／小腿 `0 0 0.45` N·m，四腿相同 |
| `simulation_viscous_friction` | `0 0 0.0175` N·m·s/rad，四腿相同 |
| `simulation_friction_velocity_scale` | 0.05 rad/s |
| `use_sim_ground_truth` | false；独立评估仍可读取真值 |

5 ms 和摩擦系数是仿真假设，**尚未通过真机辨识**。当前 250 Hz 外环的一个周期为 4 ms，仿真物理步为 1 ms。小腿附加 2:1 齿轮连杆，总减速比为 12.66；髋／大腿仍有电机内部 6.33 减速。摩擦输入已在关节输出侧，不重复乘减速比；髋／大腿附加摩擦设 0 不表示内部摩擦严格为零。

附加负载为 `-Fc*tanh(dq/0.05)-B*dq`，不包含静摩擦锁止、齿隙、正反向差异、连杆位置相关阻力或真实电流／热限制。摩擦参数接受 1 个统一值、3 个关节类型值或 12 个关节值；12 值顺序为 FR、FL、RR、RL，每腿依次髋、大腿、小腿。它们仅适用于 `motor_pd`。停机、安全输出、超时、无效反馈和时钟回退会清空延迟队列，旧包不会恢复后重放。

零额外延迟、零附加摩擦对照可显式运行：

```bash
src/custom_dog_control/scripts/run_fortress.sh gui:=true \
  simulation_command_delay_s:=0 \
  simulation_coulomb_friction:=0 \
  simulation_viscous_friction:=0
```

这仍保留外环一周期及物理步相位延迟。默认 Fortress profile 根据额外延迟派生计划接触信任 delay／ramp 为 5／10 ms，零额外延迟时为 0／0；自定义 `controllers_file` 保留其自设值，也可通过 `simulation_estimator_planned_contact_delay_s`／`simulation_estimator_planned_contact_ramp_s` 显式覆盖。这是计划接触的信任时序，**不是实测触地或足底力**。

250 Hz 估计器使用最近收到的 IMU 数据，按实际控制步长积分。本机 2026-12-01 独立只读采样中，角速度和加速度约 400 Hz，AHRS 姿态约 200 Hz，同一姿态可供两条 `/imu` 消息使用。姿态前推默认关闭，AHRS／gyro 对齐和设备内部延迟尚未标定。可选球足半径 0.026 m 只修正平地无滑动球足的速度观测和足心位置预测；不改变 NMPC/WBC 接触模型，显式 `ContactSupport.center_velocity` 仍由调用者提供。实际半径与适用条件尚未标定。

### 最新仿真结果与不足

2026-11-16 在 1000／50 Hz 下完成的[5／20 ms 配套延迟对照](../../docs/validation/delay5-comparison-20261116.json)使用相同源码、安装库和输入 profile，在两个新世界中各顺序测试 0.5／1.0 m/s，各 20 秒并最终站立 30 秒。只联动改变电机额外指令延迟及估计器计划接触信任延后，ramp 保持 10 ms；两组均通过原脚本检查，未记录名义力矩越限。1 m/s 下实际速度为 0.9586／1.0281 m/s（20／5 ms），横滚峰峰值 4.48°／2.08°，总请求最大名义限值占用 94.0%／78.2%，摆动足机身坐标 FK 误差 RMS 为 13.60／6.52 mm。5 ms 的平均高度升至 0.3461 m，0.5 m/s 高度峰峰值从 5.02 增至 7.17 mm；仍存在高度偏差和波动。仅一次前进对照，不代替多方向重复回归或真机验收。

2026-11-15 可视化展示使用当时的 1000／50 Hz 配置和 20 ms 额外延迟（当前默认已改为 5 ms），控制增益、步态、100 Hz IMU 和摩擦保持原配置，仅在隔离 profile 放开速度限制；关闭真值反馈。**一个新世界中顺序执行**前进 0.5 m/s、1.0 m/s 各 20 秒，阶段间停车，最后站立 30 秒，不是两次独立重复试验。精简证据与原始文件指纹见[展示记录](../../docs/validation/simulation-showcase-20261115.json)。

| 指标 | 0.5 m/s 阶段 | 1.0 m/s 阶段 |
| --- | ---: | ---: |
| 末 2 秒实际机身速度 | 0.5193 m/s | 0.9609 m/s |
| 全 20 秒平均机身高度 | 0.33495 m | 0.33519 m |
| 全阶段按初始航向累计横漂 | 0.0156 m | 0.1264 m |
| 第 6～20 秒横滚峰峰值 | 1.647° | 4.237° |
| 第 6～20 秒俯仰峰峰值 | 1.631° | 2.610° |
| 第 6～20 秒高度峰峰值 | 5.038 mm | 10.698 mm |
| 执行总请求峰值 | 15.534 N·m，RR 大腿 | **24.119 N·m，FL 大腿** |

两阶段脚本检查通过、无 FAULT，最终 30 秒站立高度 0.340062～0.340090 m。但 1 m/s 出现一个关节／物理步请求样本超过 23.7 N·m 名义上限、低于 26.07 N·m 保护阈值，**严格名义总力矩预算未通过**。请求样本数不等同于越限持续毫秒数。运动中仍低约 5 mm，且 1 m/s 姿态与高度晃动明显；平均高度或未触发保护不能单独代表运动品质。

这些速度／高度／姿态来自独立物理真值；总力矩为延迟执行的仿真 FF＋PD 请求，尚未扣除被动摩擦，**不是真机标定力矩或电流能力**。足端误差需明确坐标和参考定义，不能将关节 FK 误差当成世界坐标落足精度。横滚与步态相位相关不证明某一个参数是唯一原因。以上结果来自旧步态，不能用于评估当前 50 ms 四足支撑重叠的效果。

此前权重／PD／滚动估计的 16 个独立用例均完成 20 秒运动＋30 秒站立，14 个 ±1 m/s 用例均未通过侧偏检查，3 个用例名义总力矩越限、无保护阈值越限。未选出整体更优新参数；滚动估计减小估计偏差但实际速度下降，默认保持关闭。Release 构建、26 组 CTest（其中运动学估计器 22 项测试）通过，见[对照证据](../../docs/validation/wbc-weight-rolling-20261115.json)。展示的一次通过不能替代独立回归或建立可重复性。

### 历史验证索引

下列文件保留当时配置、失败与未完成范围。**历史 500 Hz、45／45／65 Kp 或 Kd 1 等数值不是当前默认值。**构建／离线测试／仿真通过均不等于真机承重运动验收。

| 记录 | 当时范围 |
| --- | --- |
| [高度与中性髋姿态](../../docs/validation/height-034-20261114.json) | 0.34 m、250 Hz IMU、500／50 Hz 低速动作 |
| [早期 500／50 Hz](../../docs/validation/trot-500-50-20261114.json) | 0.29 m、髋 ±0.14 rad；不能覆盖当前站姿 |
| [100 Hz IMU／执行器对照](../../docs/validation/imu100-actuator-20261114.json) | 含失败、重跑及可选姿态前推；未证明前推必需 |
| [不同小腿摩擦](../../docs/validation/delay20-calf-friction-20261114.json)／[同摩擦 PD](../../docs/validation/equal-calf-pd-comparison-20261114.json) | 假设摩擦压力场景与低速对照 |
| [统一增益扫描](../../docs/validation/unified-6090-speed-sweep-20261114.json) | 含 effort 保护和重复性差异，未全面通过 |
| [39 次 PD／高度对照](../../docs/validation/pd-height-comparison-20261114.json)／[9 次合并组合](../../docs/validation/combined-qz2000-kd1-20261114.json) | 历史 500 Hz，保留短测通过、长测失败 |
| [42 次延迟／参考／高度对照](../../docs/validation/delay-budget-continuity-20261114.json) | C04 采用连续性／高度修正／横向参考设置，当时运动 PD 45／45／65、Kd 1 |
| [执行预算与参考一致性](../../docs/validation/execution-budget-consistency-20261115.md) | 实验窗口及主机总力矩方案未通过完整运动回归 |
| [原始物理验收](../../docs/simulation-validation-20261102.md)／[兼容验收](../../docs/compatibility-validation-20261103.md) | 当时版本及启动辅助恢复前的行为 |

### 真机边界与状态流程

本轮硬件检查限于**零力矩、零增益通信和 IMU 数据**。以下只说明软件接口；没有自动起身、台架激励或真机行走验收。机器人只有 IMU 与关节反馈，无足底接触传感器，计划接触和运动学接触估计不能标成实测足底力。SDK `effort` 含义、力矩标定、扭矩常数 0.63895 N·m/A 的轴侧与电流约定仍需确认，暂不据此改力矩上限。

`build_real.sh` 只构建、不打开电机端口；`run_real.sh` 会进入真实硬件链路。桌面 `run_dog.sh` 释放本工具身份匹配的 mode 0 监视占用并启动真机，继承公共 250／50 Hz 配置，默认关闭 RViz 并保留单次预对位，用户显式参数可覆盖；**预对位会发送非零力矩，即使控制器仍显示 PASSIVE**，不能把该入口作为零输出检查命令。预对位关节侧幅值髋／大腿／小腿为 0.95／0.63／1.52 N·m。四个小腿仅在第二阶段向伸展方向施加 +1.52 N·m，随后释放 300 ms。通信或心跳失效时中止且不自动重试。小腿反向后的真机效果尚未验收。详细启动参数以[硬件说明](../../docs/hardware.md)为准。

2026-11-16 晚间两次真机站立在首次交接中触发策略过期。控制器会保存故障当周期的策略年龄与门限。直接真机入口和桌面 Run Dog 均默认 250／50 Hz，策略年龄上限为 40 ms，MPC_STANCE／TROT 中一次 WBC 求解无效即进入 FAULT。真实持续站立仍待验收。有效参数保存到本次 ROS 日志目录的 `real-controllers.yaml`。

真机起身目标在 1.0 秒内过渡到固定站姿。关节位置、速度、机身速度和四足策略满足条件连续 0.30 秒后，才进入 MPC 站立。
真机 Trot 的平移起步门槛为 0.020 m/s，退出门槛为 0.015 m/s。平移起步需要同一轴上有同向、有效的输入。手柄原地踏步有独立的零速请求，仍须通过使能、稳定性检查、起步驻留和新策略确认。松杆时撤销待执行的起步，诊断记录 `gait_last_start_cancel_ros_s`。若对角策略已经生效，仍要完成落脚交接。桌面真机入口默认开启 `park_in_place`、停车交接及姿态恢复。收脚独立于行走中的 Raibert 开关。正常停车时先减速并提交零速度，在 0.75 秒的退出等待期间开始收脚。当前已起摆的半步不计入，随后两组对角腿各起摆一次，第二组落地时切换到四足计划。每只摆动脚对准预测机身位置和航向下的名义足位，保留 25 mm 水平修正上限。已承重的脚保持支撑，交接通过后进入 MPC 静站。该过程不强制关节回到固定角度。

发出静站请求前，新的有效运动指令可取消收脚。额外踏步有时间上限，按默认周期从进入停止门槛起最多等 0.75 秒（1.25 个周期）就申请静站，实际交接仍须通过承重验证。姿态、下沉和倒车保护制动不等待额外换腿，趴下请求也不增加踏步。诊断 `parking_steps_active` 和 `parking_diagonals_started` 记录收脚流程和已开始的对角摆动数。

姿态预警期间，若两只回落脚都还没有加载、原对角支撑一致且优先腿持续跟踪滞后，可在已有短时辅助期间最多补偿 5 mm 下探。仍受 25 mm 位置和 0.22 m/s 速度上限约束，不叠加其他平面下探补偿，也不改变接触判据。

真机默认开启 `wbc_stance_fore_aft_hold`。从 PD 起身进入首次 MPC 静站时记录机身与四足的相对位置。交接结束、摇杆回中且四足平稳支撑 200 ms 后，若至少三脚的相对前后位移一致，WBC 按共同位移和机身反向位移中较小的一项纠偏。死区为 6 mm，参与反馈的额外误差最多 10 mm，沿机身航向的加速度修正上限为 0.30 m/s²，诊断字段为 `wbc_stance_forward_correction_mps2`。开始迈步后清除初始参考，停车不会追赶起步前的位置。

停车时，短暂的足速波动会扣减支撑面估计的稳定时间。足速过高、几何不一致或姿态不稳会清除估计。使用起步前平面辅助判断小坡度上的落脚时，需两只回落脚的高度和速度互相印证，再逐渐加载。所有支撑判断均来自 IMU、编码器与模型，无法单独确认真实触地或打滑。
倒车制动后，在四足交接确认且高度仍低于恢复门槛时，主动请求锚定抬升。允许分级恢复时，连续 240 ms 四脚静稳承重、高度较起步基线下降不超过 9 mm 且不低于名义高度减 15 mm、后小腿力矩请求低于上限的 75%，可以先恢复最多 0.20 m/s 的倒车。此时 `reverse_restricted=true`，保留原高度基线和制动条件。高度回到起步基线以下 5 mm 以内、后小腿力矩请求低于上限的 90%、四足静稳且 WBC 支撑合格连续 80 ms 后解除倒车限制。`reverse_neutral_rearm` 默认关闭。开启时跳过低速恢复，完整恢复后仍需新鲜的回中输入。持续后拉可能在恢复后重新起步。需要保持停车时应松杆。

停车交接期间也检测倾角和角速度，倾角达到 0.10 rad，或达到 0.07 rad 且倾斜角速度达到 0.40 rad/s 时，立即请求对已有支撑重新分配受限的模型力。对三脚平面附近的待落脚，持续跟踪误差可短时启用限幅补偿。常规平面确认门槛为 8 mm。边界区至 8.5 mm 需要稳定三脚平面、低足速、关节残差与试探模型负载连续符合条件 120 ms，仍需经过承重斜坡和四脚联合验证。对持续跟踪滞后的脚，跟踪补偿已运行至少 60 ms，且三只已承重腿各自的接触估计、支撑可信度和 QP 负载都合格时，允许单独复核 0～12 mm 的正间隙。必须持续 200 ms 同时满足低足速、关节残差、姿态、稳定平面和试探负载要求，任何一项不满足都会清零计时。复核后仍需加载和四脚验证。日志见 `stop_tripod_evidence_s`、`stop_probe_evidence_s`、`stop_attitude_rebalance` 和 `stop_landing_tracking_assist`。以上信号均不能代替实测足底力。

前进和倒车的静站高度基线均不超过名义高度（默认 32 cm），避免手扶抬高后，解除门槛超过控制器目标。行走时，估计高度比起步前的安静站立基线低 2.5 cm 持续 80 ms，开始限速和抬升。低 2.0 cm 持续 280 ms 则请求停车。切回站立时仍低 2.0 cm 或已进入下沉恢复的情况，会等估计高度恢复到基线以下 1 cm 以内并安静站立 200 ms，才重新允许行走。启用姿态恢复时，还要通过支撑、俯仰和后膝间隙检查。

Trot 和停车交接期间，横滚或俯仰绝对值达到 0.14 rad、倾斜角速度达到 2.4 rad/s，或倾角达到 0.07 rad 且倾斜角速度达到 1.6 rad/s，持续 24 ms 开始减速。倾角达到 0.244 rad，或达到 0.14 rad 且倾斜角速度达到 2.2 rad/s，持续 20 ms 则制动至停车。角速度取世界系水平分量的模长，排除纯偏航。制动后需安静站稳 200 ms 才解除。预警后至站稳前不强制手柄最低速度。松杆及保护减速时，移动目标刷新间隔从 50 ms 缩短到 20 ms。诊断字段为 `attitude_slowdown`、`attitude_stop_requested`、`tilt_rate_rad_s`。原有倾倒保护仍生效。

```text
若启用启动辅助：12 路反馈／接管／心跳有效 → 单次预对位 → 释放
PASSIVE → START 采零 → CALIBRATION → PASSIVE
PASSIVE → LT+A（标定有效）→ STAND_UP → MPC_STANCE
MPC_STANCE → LT+X、有效速度与新策略 → MPC_TROT
MPC_TROT → 停车与新站立策略 → MPC_STANCE
真机 LT+B → 停稳 → LIE_DOWN → 到位卸力 → PASSIVE
故障／LT+Y → FAULT → LT+B 确认 → PASSIVE（重新标定）
```

**真机 LT+B 是主动趴下，紧急情况使用物理急停或 LT+Y。** 运动中先停稳，起身中可直接回落。控制器以本次 START 首次生效的关节角为基准。四条小腿的趴下目标距关节下限至少 0.15 rad，当前下限为 −162°，对应目标约 −153.41°。标定角仍为 −161.8°。控制器经过 0.25 秒交接、2.5 秒 PD 轨迹、到位确认和 0.25 秒卸力回到 PASSIVE。默认关节侧 Kp 为 100、Kd 为 2.2。未标定、故障和停用不会触发主动趴下。详见[手柄与保护](../../docs/hardware.md)。本流程仍需真机承重验收。

真机使用 event2joy 布局，左摇杆控制前后和侧移，右摇杆左右控制转向。LT 对应旧 L2，单按 A／X 不切换模式。START 只声明当前机械参考姿态并采零，不起身；辅助结束后需重新按 START。LT+X 不能从被动状态直接起身，起身时提前按下也不排队。三轴带 0.08 死区，`vx=-LY、vy=-LX、yaw=-RX`；摇杆回中保持站立。真实 RViz 使用反馈与 FK，未标定编码器姿态和足端 TF 不代表机械零位或足底测力。

#### Orange Pi 5 Plus 实时调度

本板的 5.10 内核开启了 `CONFIG_RT_GROUP_SCHED`，用户组的实时预算为零。即使 `ulimit -r` 为 95，进程在该组中也会收到 EPERM。真机入口检测到本机已安装的 `/usr/local/sbin/qr-controller-rt` 时，仅为 `ros2_control_node` 使用该启动前缀。它把自身移到根控制组，将实时优先级上限设为 50，放弃 root 权限与 capabilities，再以 orangepi 运行。录包、手柄、IMU 和仿真沿用普通启动。系统的 RT 限流保持原值。

默认在该前缀启用时优先保障 4 ms 控制周期。主控循环申请 FIFO 50，四路串口线程 `qr-io-FR/FL/RR/RL` 申请 FIFO 45。求解调用线程 `qr-nmpc` 和 SQP 线程 `qr-sqp` 使用 SCHED_OTHER，避免持续的求解计算抢占短时 IO 和内核串口处理。主控、IO 和三个求解线程共享启动时的 CPU 掩码，本机默认为 4–7。该配置覆盖 `task.info` 中 SQP 的 `threadPriority`。

真机默认求解目标为 50 Hz。某拍计算超过 20 ms 时，下一拍可立即使用最新观测开始求解，后续最多追回 4 ms，相邻求解起点至少间隔 16 ms。若错过一整个周期则重新计时，不逐拍补算。策略年龄保护仍为 40 ms。评估时同时查看新策略频率、策略更新间隔和主控 4 ms 超期率。

本机安装的是仓库中 [前缀](../../tools/qr-controller-rt) 和 [sudoers 规则](../../tools/qr-controller-rt.sudoers) 的 root 所有副本，限定 orangepi（UID/GID 1000）和 Humble 路径。免密规则只匹配无参数的前缀。仅对它使用 sudo 直接执行，防止中间进程阻断 ROS 的停止信号。该用户可在根控制组中以普通用户权限运行控制节点及其子进程。移植前应复核主机和权限，构建不会自动安装系统配置。

使用 `taskset -c 4-7 /usr/local/sbin/qr-controller-rt --check` 可只检查权限。实际线程以 `ps -T -p <控制节点PID> -o pid,tid,cls,rtprio,psr,comm` 为准。使用 `DOG_CONTROLLER_RT=legacy` 可单次恢复原调度并保留提权前缀。使用 `DOG_CONTROLLER_RT=off` 可单次停用前缀。未安装前缀的机器沿用原启动方式。已在模拟硬件上核对控制器线程，并用虚拟串口和合成 Trot 负载做时序对照。真机 UART 延迟、承重运动和 50 Hz 持续求解仍需验证。

本板额外安装了[后台进程分核和串口调度服务](../../docs/hardware.md#orange-pi-5-plus-后台任务与串口分核)。VS Code 扩展和索引使用 CPU 0–1，电机中断使用 CPU 2–3。非绑定内核工作队列共享 CPU 2–7，控制进程仍使用大核。服务独立于 ROS 构建，切换前应先停止运控。

### 日志、辨识与测试

250 Hz 并行通信在已标定的全机混合控制阶段支持有界恢复。迟到的完整回包优先补读，确实零字节时全机每轮最多重发一次，常规恢复整轮限时 3.25 ms。若主机晚读时已有完整回包，髋或大腿补读后整轮须在 4 ms 内完成。仅当所有异常均为每路最后一台电机的完整排队回包时，才允许整轮最多 6 ms，不增加等待或重发。恢复后要连续 25 轮正常才能再次尝试。未恢复及电机内部故障继续触发保护。查看 `io_recovered_rounds`、`io_last_event`、`io_event_joint` 和 `io_motor_error`，详见[通信条件与零输出复现](../../docs/hardware.md#250-hz-并行通信和短时恢复)。

桌面 Run Dog 简略显示启动、模式、录包和报错信息，完整输出保存在 `launch.log`。传入 `compact_terminal:=false` 可显示完整终端输出。

`~/diagnostics` 按 ROS 时间约 10 Hz 发布，包含关节反馈、控制器五分量请求、手柄门限、策略和 WBC 状态及定时统计。周期／IO P99 由最近 512 个样本计算；`io_period_ms` 是整轮主机收发耗时，既非单电机单向延迟，也非机械响应延迟。真机默认保存 `control-diagnostics.jsonl`，每段最多 16 MiB，保留初始段与最近三个分段；`record_diagnostics:=false` 可关闭。控制器请求不是最终 SDK 报文，SDK effort 尚未完成物理标定。

WBC 求解回放可在启动前设置环境变量 `CUSTOM_DOG_WBC_REPLAY=1`，同时开启逐周期记录。额外的 `wbc_replay.*.bin` 保存对角支撑和进入下一对角前四足重叠时的求解输入，包括关节速度历史、支撑足运动权重和力矩边界。在工作区用 `cmake --build build/custom_dog_control --target replay_wbc` 构建离线工具，加载工作区环境后执行 `python3 tools/replay_wbc.py /日志目录/cycle-trace/wbc_replay.*.bin`。工具在相同输入上比较两种加速度任务，并用录制的前馈力矩校验复算。

Run Dog／`run_real.sh` 默认在工作区的 `log/rosbag/` 下保留最近三次有效录包，从新到旧为 `latest/bag`、`previous-1/bag`、`previous-2/bag`。录制中写入 `.recording/bag`，异常退出时和下次启动时会尝试恢复已落盘的 SQLite 记录，必要时重建索引。通过校验且含控制器诊断的恢复包带 `.recovered` 标记，和正常有效包一起轮换。空录制不会挤掉历史录包。无法验证的中断数据另在 `interrupted/bag` 暂存最近一份，未写入磁盘的消息无法恢复。仅管理带本录包器所属标记的目录。录制现有 IMU、完整关节反馈、手柄、诊断、模式、接触计划、里程计、TF 和模型话题，`/cmd_vel` 有发布者时也会录制；不增加发布频率。每次录包按 64 MiB 分片，保留首片与最新七片，通常约 512 MiB 加写入边界开销，长运行的中间片段会丢弃。`record_bag:=false` 可关闭，`bag_directory:=/绝对路径/latest` 可改目录；直接 `ros2 launch` 且未设置 `CUSTOM_DOG_ROSBAG_DIR` 时默认为 `~/.ros/custom_dog/rosbag/latest/bag`。

在工作区根目录加载 ROS 环境后，可离线分析已保存的 bag 或 `control-diagnostics.jsonl`，无需回放或启动控制器。省略输入路径时，工具按修改时间选取工作区、已配置录包目录和 ROS 启动日志中最近的记录，结果中保留来源路径。报告按模式列出各关节的跟踪误差、同一采样时刻的 FF＋PD 请求，以及首次记录的 FAULT。

```bash
source src/custom_dog_control/scripts/env.sh
python3 tools/analyze_control_recording.py --output log/analysis/control-summary.json
```

[12 月 25 日的三份录包分析与对照](../../docs/rosbag-validation-20261225.md)包含首次通信故障、分腿跟踪时移、同拍 P／D 分量和仿真结果。`python3 tools/analyze_joint_tracking.py 录包目录` 读取所有分片，要求诊断和 `/joint_states` 时间与关节值能够配对。闭环跟踪时移不能直接替代电机延迟。

普通运动包中的 SDK effort 缺少独立的关节侧力矩标定。台架若另有已标定的 `JointState` 同步记录，应使用关节侧速度（rad/s）和克服传动阻力所需的有符号力矩（N·m）。测量条件为无接触、已消除重力与夹具负载、包含双向多档匀速及重复段。[`fit_calf_friction.py`](../../tools/fit_calf_friction.py) 从该话题提取匀速段，按腿拟合库仑摩擦和黏滞系数，并报告留出数据上的力矩预测误差。运行 `python3 tools/fit_calf_friction.py --help` 可查看输入字段和试验参数。

真机完成趴下后，再次起身请先松开再按 LT+A。如果只有一条小腿轻微低于下限，控制器显示 `STAND_RECOVERY`。保持按键，最多 0.35 秒内尝试低增益回收，松开即取消。超出恢复范围会拒绝起身，请检查位置和机械干涉，不要反复强推。

真机入口默认另开 `cycle_trace:=true`，在**本次 ROS 日志目录的 `cycle-trace/`** 保存逐周期二进制记录（默认 Run Dog 约 250 Hz，随实际 update/read 执行，不额外补帧）。真机启动前和正常退出时，按同一 ROS 日志根目录下的启动时间保留最近三次有数据的真机逐周期记录。仅清理已关闭且可识别的真机二进制记录，保留文字日志、诊断和仿真数据。控制记录包含策略序号、同一查询时刻的新旧名义参考、插值节点、WBC 参考及 QP 力矩/建模 PD、最终控制接口五分量和同反馈样本的 FF/P/D；硬件记录包含上一 `write()` 的整数时间戳与序号、限幅后的命令、下一 `read()` 各电机最终 17 字节发送包、16 字节接收缓冲及 SDK 调用时刻/验收标志。本机控制管理器会分别采样 `update()`／`write()` 的 ROS 时间，不能假设两者相等；分析器使用源 `write()` 的单调时间落在控制结束至下一周期开始的唯一区间，并核对完整五分量命令，不能按文件行号或最近 ROS 时间硬配。后台写盘，控制线程仅复制到预分配队列，满队列丢记录且计数；每流按 64 MiB 分片，保留首片及最新三片，约 256 MiB。首次 FAULT 或预对位中止后，控制与硬件流各继续记录最多 500 拍（250 Hz 下约 2 秒）再冻结，避免后续停机数据覆盖故障。提前退出只保留已有记录。同一次启动复位后不会重新开启这两路记录，rosbag 继续按原规则录制。写盘失败仅停记录。`cycle_trace:=false` 可关闭；它独立于 rosbag 和 10 Hz 诊断，也不启用仿真 trace。

离线运行 `python3 tools/analyze_cycle_trace.py --trace-dir /本次ROS日志目录/cycle-trace --output /分析输出目录`（从工作区根目录）。分析关联命令与发送，分别检查策略替换、同策略 q/dq、软件 FF＋PD 与 QP 建模总请求、SDK 编码和等待下一 `read()` 的时间，并报告缺口、丢帧及未正常关闭的文件。SDK 边界时刻不是设备实际执行时刻；合成力矩是软件请求，不是测得的电机力矩。上述记录与离线核验不构成承重/行走验收。

`simulation_control_trace` 默认关闭，仅用于仿真。v5 保留 v4 的 297 个数值并追加各腿模型法向力和反馈比例。v6 保留 v5 的 310 个数值并追加停车交接状态、各腿载荷比例、WBC 支撑模式及高度恢复参考。腿顺序为 FR、FL、RR、RL。独立的 [`run_timing_identification.py`](../../tools/run_timing_identification.py) 现可按顺序执行 mode 0 全零并行 IO、隔离数值控制负载和只接收 IMU 时序检查，记录统一单调时钟、逐电机 SDK 边界、最终报文及隔离估计器使用的帧编号。2026-11-16 的整轮 IO／含计算 P99 为 1.77／3.05 ms，未满足 1 ms 预算，见[硬件说明](../../docs/hardware.md)。该工具使用隔离计算负载和主机侧观察。250 Hz 控制记录适合核对下一轮发送包和步态换相，10 Hz 诊断可查看运行状态。

已有构建的离线回归入口：

```bash
source src/custom_dog_control/scripts/env.sh
colcon test --packages-select custom_dog_control --event-handlers console_direct+
colcon test-result --verbose
```

离线测试不启动真机运动，测试数量与结果应对应具体提交和证据文件；更新 README 本身不构成新一轮仿真／真机验收。

### 主要实现入口

| 文件 | 职责 |
| --- | --- |
| [ControllerLifecycle.cpp](src/controller/ControllerLifecycle.cpp) | 参数、模型、线程与 ROS 生命周期 |
| [NmpcWbcController.cpp](src/controller/NmpcWbcController.cpp) | 主周期、估计、策略评估、安全检查 |
| [ControllerStateMachine.cpp](src/controller/ControllerStateMachine.cpp) | 标定、起身、站立、Trot 与交接 |
| [ControllerDiagnostics.cpp](src/controller/ControllerDiagnostics.cpp) | 10 Hz 诊断与可选仿真 trace |
| [NmpcBackend.cpp](src/nmpc/NmpcBackend.cpp) | NMPC 线程、参考、WBC 与策略重置 |
| [WeightedWbc.cpp](third_party/legged_wbc/src/WeightedWbc.cpp)／[WbcBase.cpp](third_party/legged_wbc/src/WbcBase.cpp) | QP 任务、约束与求解 |
| [JointCommandUtils.hpp](include/custom_dog_control/control/JointCommandUtils.hpp) | 五分量采样预算及交接计算 |
| [UnitreeSystemInterface.cpp](src/hardware/UnitreeSystemInterface.cpp)／[IOSDK.cpp](src/hardware/IOSDK.cpp) | 真机接口、标定与四路 RS485 通信 |
| [FortressMotorSystem.cpp](src/hardware/FortressMotorSystem.cpp) | 五分量延迟队列及物理步电机 PD |
| [ModelCache.cpp](src/nmpc/ModelCache.cpp) | 按模型、配置与架构区分 CppAD 缓存 |

上游 `LeggedInterface` 与 `WeightedWbc` 使用固定来源；第三方作者、许可证和来源哈希测试保留。生成的 `external` 工作区、构建产物、大规模日志及视频不提交。

### 2026-12-22 承重、柔顺性与倒车恢复试验

`run_dog.sh` 和 Fortress 共用 `control_profile`。默认使用 `baseline`。真机最终生效值以当次日志的 `real-controllers.yaml` 为准。以下配置只用于对照，尚未通过真机运动验收。标定、起身 PD、急停、通信和策略超时、关节与力矩保护保持原设置。

| 配置 | 相对基线的变化 |
|---|---|
| `load_transfer` | 四足支撑改为 60 ms，法向力斜坡改为 48 ms，保留承重重分配。机身任务改用关节速度参考差分作为对照。 |
| `wbc_smooth` | 四足支撑改为 60 ms，法向力斜坡改为 48 ms，沿用基线的 QP 关节加速度耦合。 |
| `compliant` | 在 `wbc_smooth` 的基础上，MPC 髋、大腿、小腿 Kp 取 34.56、34.56、51.84，Kd 仍为 2.2。 |
| `optimized` | 启用倒车回中确认。真机停车支撑校验与桌面默认配置相同。NMPC 权重、关节 PD、力矩保护均沿用基线。原有高度、安静站立和后腿力矩恢复条件满足后，原输入源三轴连续回中 100 ms 才重新允许倒车。重复时间戳不计时，断流超过 50 ms 重新计时。 |

所有配置共用以下站姿、摆腿参考和转向保护。

- 默认两组对角腿每隔 300 ms 轮换，交接时有 50 ms 四足支撑。仅在直接换相时，`trot_feedforward_transition_s` 将上一拍前馈力矩逐步过渡到本拍 WBC 前馈。默认 12 ms，250 Hz 下共三拍。当前关节目标、速度和 PD 保持原值。设置为 0 可关闭。若任一关节的过渡前馈或含 PD 的采样总力矩超出上限，整帧取消插值。默认 Standing Trot 有四足支撑重叠，因此不启用该插值。停车交接、主机总力矩模式及预测力矩窗口也不启用该插值。日志中 QP 原始解与最终前馈可能不同。

- 在水平机身坐标系，四个足端球心相对各自大腿轴向后 20 mm，前脚 X 为 +165 mm，后脚 X 为 −205 mm。名义机身高度 320 mm，足球半径 26 mm。PD 起身终点、NMPC 初值和运行名义关节角均为每腿 `[0, 0.848643, -1.587838]` rad。水平轨迹从实际起摆点出发，每步只计算一次基准偏移。
- `stance_recenter` 使用启动时按模型和名义姿态计算的四足中心相对质心偏移（当前 −9.66 mm）。逐拍检查与该基准的差值，正值表示足端中心比目标靠前。偏差绝对值达到 25 mm，首次 PD 交接结束后需持续静稳 200 ms，停车后需完成支撑交接并持续静稳 150 ms。已有高度或调平恢复也会更新前后目标。满足足端平面、跟踪与支撑检查后固定足端，在 15 mm 死区内减速停止。每段静站累计移动上限 30 mm，重新锚定不重置额度。速度上限 20 mm/s，加速度上限 0.10 m/s²，按 10 mm 超前量制动。查看 `stance_com_target_m`、`stance_com_error_m`、`park_forward_shift_m` 和 `wbc_lift_status`。停车恢复依赖 `trot_stop_recovery`，支撑判断使用模型和关节反馈。
- 横向以四足中心相对模型质心的偏移为准，向左为正。静稳时间与前后恢复相同，偏移达到 15 mm 开始回正，进入 5 mm 内停止。每次站立累计横移约束为 30 mm，速度上限 25 mm/s，加速度上限 0.10 m/s²，提前 10 mm 制动。见 `stance_lateral_error_m` 和 `park_lateral_shift_m`。旧版水平摆动整形在接近直行且前后两组脚都偏向同侧时，起摆锁定最多 10 mm 的反向修正，随摆动相位平滑加入。主动横移和转弯时不新建纠偏。
- 姿态减速后，倾角回到 0.10 rad 以内且倾斜角速度不超过 1.2 rad/s 持续 80 ms，仍有同向输入时允许按加速斜率恢复至限加速请求的 70% 以内，前进、倒车、横移和转向上限分别为 0.60、0.20、0.25 m/s 和 0.90 rad/s。见 `attitude_recovering`。下沉恢复和强制停车仍优先。
- 默认快抬慢落轨迹使用 `swing_trajectory_config.softLandingApexPhase=0.40`、`descentEasing=0` 和 `touchDownVelocity=0`。默认摆动 250 ms，第 100 ms 达到 10 cm，余下 150 ms 下降。默认开启 `slowApproach=true`，按下降时长分段制动。默认平地轨迹的下降速度峰值约 1.36 m/s。最后 66 ms 从距落足平面 13.2 mm 处以 0.50 m/s 进入低速接近段，距平面 10 mm 时约 0.47 m/s，计划触地时速度和加速度归零。关闭 `slowApproach` 可恢复原快抬慢落曲线。关闭低速接近并省略顶点比例或设为 0 时使用原样条。实际抬脚高度及触地速度取决于地面和执行跟踪，控制器没有足底触地传感器。
- 真机启动时随 Raibert 开启 `smooth_swing_xy`，从反馈推算的起摆点向目标落点做世界系五次插值。快抬慢落配置下，在摆动 50% 时更新一次落点，至 80% 完成修正（最多 12 mm、0.4 m/s）。水平参考在摆动 85% 时到达落点并保持零速度，给提前落地留出 37.5 ms（250 ms 摆动）。旧版对称轨迹在最后 30% 混回实时策略。水平平滑修正限制为 25 mm，旧路径另有后腿偏移。水平速度修正上限仍为 0.8 m/s。触发限幅、落点无效、逆解越界或已进入停车交接时，不能保证执行零速端点。WBC 与电机共用修正后的关节参考，诊断字段为 `shaped_swing_legs`。
- 真机默认开启 `raibert_foot_placement`，需要快抬慢落轨迹。使用 `run_dog.sh raibert_foot_placement:=false` 可单次关闭 Raibert 和水平整形，恢复 NMPC 水平参考。Fortress 默认关闭这两项。启用 Raibert 时，控制器用 URDF 和 `nominal_joint_positions` 计算各腿相对水平机身的基准足位。每次起摆和半程更新只取 NMPC 预测的触地机身位置及航向，忽略该时刻预测腿形。上一脚只决定起点。此时关闭固定后移和直行横向纠偏。
- 在机身航向系内，以半个支撑时长乘估计速度，再加 0.035 s 乘估计速度与有效速度指令的差，形成平移前伸量。相同规则用于转向角，限制在 ±0.30 rad。旋转名义足位后叠加平移，相对名义足位的总前后、左右偏移分别限制在 ±100、±65 mm。默认步态下半个支撑时长为 175 ms。相对实时策略的水平修正仍限制在 25 mm。两条腿均完成整形且对角支撑直接切换时，用 40 ms 接回支撑参考。默认四足重叠时不触发该回接。这是 WBC 和电机共享的有界摆动参考，NMPC 没有新增硬约束，支撑脚也不会被主动拖回名义位置。
- `nmpc_touchdown_weight` 控制 NMPC 触地事件的横向位置软代价，前后权重为其一半。默认 0，关闭此软代价。正权重要求开启 `raibert_foot_placement`。启动参数允许单次覆盖，试验权重 30 对应前后 15、横向 30。真机配置未自动启用这项试验。
- 每次 SQP 求解前固定一组与 WBC 共用公式的航向系目标。只在计划接触变化时，对即将进入支撑的足端计算水平误差。使用预测关节角及机身俯仰、横滚计算足位，去掉基座平移与偏航。SQP 通过动力学和接触约束联合优化接触力及关节速度。代价按事件计，不乘离散时间步长。静态支撑、离地和原有支撑脚不加此项。WBC 仍按实际起摆状态和半程更新执行有界轨迹，两层采样时刻不同。软代价无法保证实际接触位置或阻止静站滑移。
- `python3 tools/compare_control_trials.py --footprint 旧试验目录 新试验目录` 校验手柄输入一致性，计算仿真中完整对角支撑中点及末尾 300 ms 四足静站的水平足位均方根偏差。计算用仿真姿态和关节角，在机身航向系内比较，单位 mm。接触时段取自计划，不能作为足底实测。
- 2026-12-23 的五段手柄输入在平地 Fortress、250 Hz 控制下对照。开启后支撑中点和停车足位偏差均减小，但运动期间控制器侧合成力矩请求的单拍变化 P99 均上升。直行俯仰峰值从 2.48° 升至 3.98°。换向停车片段中左前小腿请求峰值为 44.74 Nm。尚未在真机验证，不能据此认定落地冲击已减小。
- 旧路径 `rear_touchdown_backshift_m=0.030`，可设为 0 恢复原落点。RR、RL 起摆时锁定 NMPC 预测的触地航向，沿该航向向后偏移 30 mm。偏移用同一条五次曲线从零增加，半程落点更新只计算策略本身的变化。后腿相对即时策略的总水平偏差上限为 30 mm，遇到限幅或跟踪误差时实际位移可能更小。仅在对角腿直接换相时，完成摆动修正的后腿用 40 ms 平滑接回支撑关节参考。前腿、摆动高度、起身和静站名义角不变。
- Trot 中已提交转速绝对值达到 0.60 rad/s 时，监测高度 ≤ 30.5 cm、横滚绝对值 ≥ 0.070 rad 或估计后膝间隙 ≤ 9.5 cm。风险持续 24 ms 后，按三项中最不利的余量，将转速上限平滑调至 0.40～1.20 rad/s。预警边界对应 0.80 rad/s。查看 `turn_cap_rad_s`，未限转时显示 0。高度 ≥ 31 cm、横滚绝对值 ≤ 0.045 rad 且间隙 ≥ 10.5 cm 满 200 ms 后解除，退出行走也会清除。原下沉停车逻辑独立运行。`rear_knee_clearance_est_m` 取后膝轴下方 22 mm 与最低球足底面的高度差，仅供平地估算。限转状态见 `turn_sag_limited`。
- `run_dog.sh` 默认启用停车交接与高度恢复。四脚完成交接、机身角速度 ≤ 0.35 rad/s、线速度 ≤ 0.10 m/s 且俯仰与横滚绝对值均 ≤ 0.30 rad 时，按反馈关节角、估计姿态和 URDF 质心求静力平衡。每脚参考至少为体重的 2%，遵守当前上限，合力抵消重力，俯仰与横滚合力矩为零。无可行解或机身仍在快速运动时沿用投影后的策略。已确认停车期间每个力分量每拍最多变化 1 N（250 N/s，步长最多 4 ms）。`wbc_parked_load_balanced` 表示选中了平衡目标，实际 QP 解仍受动力学和力矩限制，不能据此认定足底已实际承重。

`run_dog.sh` 默认传入 `trot_stop_recovery:=true`，真机启动配置会同时开启 `posture_recovery`。直接用 `run_real.sh` 时需要显式启用。诊断字段 `stop_posture_recovery` 显示实际开关状态。

- **再次起步**。首次起身和停车后，稳定四足策略下须连续 100 ms 满足俯仰绝对值 ≤ 8°、估算后膝间隙 ≥ 80 mm、两前腿 WBC 法向力之和 ≥ 体重的 20%。随后仍需要有效的摇杆意图和正常起步等待。条件不足时继续主动站立，不增加新的 FAULT。开始有意卸载后只复核姿态和后膝间隙。取消时若已经收到对角策略，仍走停车交接。查看 `stance_start_check` 和 `stance_front_qp_ratio`。这些量来自模型和运动学，不能证明足端实际着地。
- **停车后的重心恢复**。四足交接完成后重新捕获前后位置。静止保持时，机身后退与至少三脚相对运动一致、且与足端中心相对质心的偏差同向，才沿航向纠偏。若足端中心比相对质心的名义位置靠前超过 75 mm、两前腿 QP 合力低于体重的 25%，持续 60 ms 后请求锚定恢复，查看 `stance_support_recovery` 和 `wbc_lift_status`。锚定已生效、前腿模型负载仍有体重的 5% 至 25% 且机身落后时，WBC 按最多 10 mm 的差值提供额外前向纠偏。常规停车纠偏增益 20，最大 0.20 m/s²，两种纠偏不相加。最大关节跟踪误差从 0.08 rad 到 0.18 rad 时逐步降低参考推进速度，原有跟踪、支撑和限位检查继续生效。
- **弱前腿复核**。某前腿持续疑似卸载、距局部支撑面不超过 10 mm、QP 法向力低于体重的 5%，其余三腿支撑相容且各高于体重的 2%，后腿合计至少 65%，两前腿合计在 5% 至 25% 之间时，重心恢复的偏差门槛降至 60 mm，前向纠偏增益为 30，保留原加速度和行程上限。`stance_weak_front_leg` 为 0（右前）、1（左前）或 `null`。按反馈姿态和模型质心重算四足静力平衡，在各腿限幅和力矩平衡允许时，尝试将弱腿垂向力参考补到体重的 5%。参考仍受变化率限制，QP 解与实物受力可能不同。
- **停车后静站保持**。启用停车高度恢复且四脚完成承重交接后，机身、足端和支撑面连续稳定 40 ms 才记录四足锚点。即使没有高度或调平请求，WBC 和电机也继续共用锚定关节参考。再次起步、退出静站或新一轮停车会结束本次保持。PD 起身和 Trot 交接仍用原路径。
- **足距漂移**。对比六组脚间距离与建锚时的差值，查看 `wbc_lift_status`。正常静站为 `footprint_hold`，最大差达到 10 mm 时提示 `footprint_warning`。超过 10 mm 持续 80 ms 或达到 20 mm 且预警已持续 40 ms 时进入 `footprint_drift`，制动前后和横向重心平移，保留可行的调平与高度恢复。静稳且最大差回到 6 mm 以内连续 200 ms 才解除。足距由关节反馈与模型计算，不能检测四脚一起平移。原锚点偏离超过 50 mm 时暂停逆解运动，保留本次停车的参考。持续漂移时，关节目标与反馈的差值超过 0.15 rad 后按限速、限加速度退让（`footprint_yield`），不会瞬间裁剪目标或强拉承重脚。

- **跟踪滞后时重新规划**。仅限停车完成后，机身及足端低速、足端几何和支撑多边形合格、接触估计有效且无疑似踩空或打滑时，最大关节误差在 0.16–0.24 rad 持续 80 ms 后可进入 `wbc_lift_status=rejoining`。常规重建要求足距偏差小于 10 mm 且漂移已解除。前腿弱支撑、机身比恢复目标低至少 30 mm 时仍允许原有的承重恢复重建一次，保留上一拍位置、速度及已用平移额度。关节速度目标上限 0.8 rad/s，按 40 rad/s² 制动。误差回到 0.10 rad 内且机身参考接近反馈后恢复抬升，后续高度与倾角目标最多领先反馈 6 mm 和 0.018 rad。逆解不可行时沿用原静站平滑回退。

- **仿真对照**。`parked_recovery_trial` 默认关闭，真机忽略。仅在四足停车锚定恢复时试验将前移速度和累计位移上限从 20 mm/s、30 mm 提高至 40 mm/s、60 mm。支撑平稳时另加有界的高度和俯仰反馈，在默认增益下分别由 80、100 提至 100、130。电机关节 PD 不变。

- **提前落脚**。在预计换相前最后 100 ms 内，已请求停车、预计本步内满足停车等待时间，或进入停车等待且下沉恢复已将有效速度降到退出门槛以内时，摆动脚开始平滑下降。在 80 ms 内平滑增加修正量，额外下调上限 11.5 mm，靠近原支撑脚的参考高度时减弱，距较高支撑脚 2 mm 以内不再增加下压。新策略不会重启同一步的下降。恢复推杆可以取消等待，当前摆动仍完成落脚。关节位置、速度参考由 WBC 与电机共用。该动作不授予接触资格，`stop_descent_envelope_m` 只是当拍修正上限。
- **落脚跟踪**。优先回落脚仍高出估计支撑面 15–60 mm、相对竖向速度绝对值不超过 0.15 m/s 且未试加载，连续 24 ms 后渐增该腿大腿和小腿的 Kp。增幅最多 20%，单关节当前采样的额外 P 项不超过 1 N·m，每次停车累计激活最多 320 ms。查看 `stop_landing_tracking_assist`。常规行走增益不变。
- **交接判据**。重心偏离原对角线超过 2 cm 时优先下探同侧的回落脚。两只回落脚都要通过原有高度、速度和渐进加载检查。四脚加载完成后，要求 WBC 解的总垂向力至少为模型体重的 85%，四脚各至少为 2%，横滚、俯仰绝对值均不超过 0.25 rad，机身角速度模长不超过 0.35 rad/s。上述条件须连续满足 12 ms，每拍最多累计 4 ms，切换当拍复核姿态。任一条件失效就继续交接并重新计时。可查看 `stop_qp_load_ratio`、两只回落脚中较小的 `stop_qp_min_return_ratio`、`stop_attitude_ok` 和 `stop_qp_supported_s`。
- **承重不足**。优先回落脚持续 24 ms 未承重，或总垂向力或任一已完成加载的脚持续 12 ms 低于门槛时，`stop_redistribute` 保持到交接结束。有可用几何信息时，按当前足端相对质心的位置，在已完成加载的脚之间重新分配垂向力参考。四脚优先求静力平衡，两脚、三脚或四脚静力平衡不可行时，在各脚力上限内减小剩余倾覆力矩。新脚满足条件后随即纳入分配。悬空、试探或加载中的脚不分担额外缺口。力参考沿用每分量 250 N/s 的变化率限制与当前接触上限。没有足底力传感器，模型负载无法证明真实触地。若始终只有两脚符合条件，控制器继续尝试落脚，无法保证仅靠对角支撑恢复平衡。

真机的四个对照配置均需要启用 `trot_stop_recovery`，桌面入口默认已启用。单因素试验可复制控制器 YAML，分别设置 `wbc_redistribute_trot_load`、`wbc_use_joint_acceleration_decision`、`wbc_smooth_static_force`、`wbc_support_torque_continuity_weight` 或 `imu_innovation_limit_deg_s`。静站力参考平滑仅在安静四足、无换相、无锚定及高度恢复时作用。姿态校正限速默认 0，正值限制陀螺积分后的姿态校正，原始姿态仍参与倾倒保护。

诊断中先看 `reverse_block_reason`、`reverse_blocked_s`、`reverse_recovery_target_m` 和 `wbc_lift_status`。换相时看 `wbc_unallocated_load_n`、`wbc_transfer_compute_us`、策略、参考和 QP 的各脚法向力。接触资格来自运动学估计，机身承重能力仍需独立验证。

[闭环筛选记录](../../docs/validation/control-screening-20261222.json)使用同一段 3,067 帧侧向手柄输入。每组 3 次，每次 48 次对角支撑转四足支撑。计数条件为相邻两拍的 QP 垂向合力下降超过 50 N。其余列为三次运行各自指标的中位数。

| 配置 | 下降次数 / 144 | 最低真值高度 cm | 横滚峰值 ° | 单关节前馈变化 P99 Nm |
|---|---:|---:|---:|---:|
| 基线 | 141 | 32.65 | 3.87 | 8.55 |
| 仅重分配 | 0 | 32.94 | 4.69 | 8.33 |
| 仅关节加速度决策 | 141 | 32.63 | 3.31 | 6.72 |
| 两项组合 | 43 | 32.88 | 4.83 | 6.34 |

重分配改善了换相力连续性，横滚峰值仍需优化。部分重复跨越诊断代码构建，记录中保留了各次库指纹。同一段手柄输入叠加实测残差与时序后，关闭预测预算的基线完成回放并回到四足静站。4 ms 有符号力矩预算出现 QP 不可行，8 ms 预算触发仿真姿态验收上限。两项都保持关闭。尚未验证实机倒车、关节柔顺性和连续运动。

#### 复现实验

在工作区根目录运行。以下命令只启动隔离的 Fortress。选空闲的本机 ROS 域，每次使用新输出目录。选择不含按键的运动段，所有时间均为 ROS 纳秒。手柄按消息头，IMU 按录包接收时间，电机按硬件管理器时间。以下窗口只适用于 12 月 22 日 17:07:56 的记录。更换录包需要重新选择静止时间段，不能使用运动数据估计静态噪声。

```bash
source src/custom_dog_control/scripts/env.sh
session="$HOME/.ros/log/2026-12-22-17-07-56-548789-orangepi5plus-5977"
bag=log/rosbag/latest/bag/bag_0.db3
out=$(mktemp -d)
python3 tools/export_fortress_joy.py "$bag" "$out/input" \
  --start-ns 1797930554100000000 --end-ns 1797930567080000000
python3 tools/export_sim_measurements.py "$bag" "$session/cycle-trace" "$out/data.npz" \
  --imu-ns 1797930478750000000 1797930480800000000 \
  --motor-ns 1797930482750000000 1797930483300000000 \
  --motor-ns 1797930574300000000 1797930575800000000
for profile in baseline load_transfer
do
  ROS_DOMAIN_ID=95 taskset -c 4-7 tools/run_control_trial.sh "$out/input" "$out/$profile" \
    "$session/real-controllers.yaml" "$profile" combined "$out/data.npz"
done
python3 tools/compare_control_trials.py "$out/baseline" "$out/load_transfer"
python3 tools/replay_wbc.py "$out/baseline"/trace/wbc_replay.*.bin > "$out/check.csv"
python3 tools/replay_wbc.py --redistribute "$out/baseline"/trace/wbc_replay.*.bin > "$out/transfer.csv"
```

用 `cmake --build build/custom_dog_control --target replay_wbc` 构建离线工具。采集完整求解输入需同时打开周期记录和环境变量 `CUSTOM_DOG_WBC_REPLAY=1`，上面的脚本已设置。先用原分支复算前馈，允许误差 0.001 Nm。重分配复算需要新的 2496 字节记录，逐帧沿用录制状态与上一拍历史。闭环结果另看模拟电机、独立物理真值和停车恢复。

仅有 rosbag 时，`python3 tools/export_sim_measurements.py --imu-only BAG.db3 OUT.npz --imu-ns 起点 终点` 可提取机械静止窗口的 IMU 残差，要求原始 IMU 400 Hz、每两帧更新一次姿态。仅限 `clean` 和 `imu`，保留已有仿真电机延迟、摩擦设置。其他场景需要完整电机记录。

`measurement_scenario` 默认 `off`。使用同一 NPZ 和种子比较 `clean`、`imu`、`joints`、`timing`、`combined`、`jump`。这六组都按 400 Hz 惯性和 200 Hz 姿态采样。`jump` 在仿真约 10 秒注入一次 4.3° 偏航扰动。时序组取同一轮 12 轴最晚的反馈解析至下一包 SDK 调用间隔，扣除已有的一轮等待，不再叠加默认的 5 ms。该近似不含电机内部延迟。静止关节残差含量化、微动和测量噪声，未辨识足底摩擦和实测关节力矩。

## English

Desktop Run Dog selects the [iPhone LAN pad](phone/README.md#english) when no Xbox-compatible gamepad is available. Both modes enable startup alignment by default. It uses a dedicated `/phone_joy` input with no fallback to `/cmd_vel`. The flat-ground speed sweep reports rear hip height and estimated knee clearance during both motion and braking. It combines independent odometry with joint feedback and subtracts a 22 mm housing allowance from the knee axis. The point-foot model has no thigh or calf collisions.

**On hardware, LT+B requests a controlled return toward the START pose.** Each calf target stays at least 0.15 rad above its lower limit. With the current −162° limit, the target is about −153.41°. The START calibration stays at −161.8°. During Trot the controller parks first. The default 2.5 s PD trajectory follows a 0.25 s handoff. Once settled, the controller fades the gains over 0.25 s and enters PASSIVE. LT+Y takes priority and immediately requests a software emergency stop. In FAULT, LT+B only acknowledges the fault. A new calibration is required. Loaded physical operation remains unverified.

The optional board services pin editor extensions and indexers to CPUs 0–1 and route motor UART interrupts to CPUs 2–3. Unbound kernel workers share CPUs 2–7 system-wide. The control process still uses the large cores. Stop robot control before changing this profile.

On this RK3588 board the optional root-owned `qr-controller-rt` launcher moves only the real controller manager and its descendants into the root cgroup. It drops privileges before executing ROS. With this prefix the manager requests FIFO 50 and the four serial workers request FIFO 45. The NMPC caller and SQP workers use SCHED_OTHER. The three solver threads share the inherited CPU mask with control and IO (CPUs 4–7 by default). At 50 Hz the solver can recover up to 4 ms of drift, keeping successive starts at least 16 ms apart. A full missed period resets the schedule. The 40 ms policy age limit is unchanged. Use `DOG_CONTROLLER_RT=legacy` to retain the prefix and restore the previous thread policies, or `DOG_CONTROLLER_RT=off` to bypass it. Mock hardware and PTY timing checks do not establish physical UART timing or loaded-motion performance.

The default soft landing profile uses `softLandingApexPhase=0.40`, `descentEasing=0` and `touchDownVelocity=0`. A 250 ms swing reaches its 10 cm peak at 100 ms and descends for 150 ms with zero scheduled terminal velocity and vertical acceleration. With `slowApproach=true`, downward reference speed peaks at about 1.36 m/s on level ground. The final 66 ms begin 13.2 mm above the landing plane at 0.50 m/s. At 10 mm the speed is about 0.47 m/s. Set `slowApproach=false` to restore the squared cubic descent. With `smooth_swing_xy`, the horizontal target is refreshed once at 50% of swing. A quintic correction of up to 12 mm finishes by 80%. The foot reaches the target at 85% of swing and holds zero horizontal reference velocity for the remainder. Tracking error, joint limits, fallback paths and early or late contact can change the actual landing speed. Disable `slowApproach`, set the apex option to zero and `descentEasing=0.60` for the previous profile.

The hardware launch enables `raibert_foot_placement` and `smooth_swing_xy` by default with the soft landing profile. Use `run_dog.sh raibert_foot_placement:=false` to disable both for one run and use the NMPC horizontal swing reference. Fortress defaults to both options off. With Raibert enabled, each foot starts from its own nominal FK in a level base frame. Predicted touchdown XY and yaw anchor the target. Half a stance of measured motion (175 ms by default) plus 35 ms of measured minus requested velocity sets the lead and turn. Turn is limited to ±0.30 rad and the combined fore-aft and lateral offsets to ±100 and ±65 mm. The current policy correction remains capped at 25 mm. This bypasses the fixed rear offset and straight-line lateral correction. Both legs blend back over 40 ms only on a direct diagonal change after a fully shaped swing. The default four-foot overlap skips this blend. These bounded WBC and motor references do not constrain NMPC touchdown or move a planted foot. Use `tools/compare_control_trials.py --footprint` on matched Fortress runs to check mid-support and parked horizontal RMS errors in mm.

The experimental `nmpc_touchdown_weight` defaults to zero. With Raibert enabled, a positive value adds a per-event cost for newly supporting feet only. Each solve freezes a heading-frame target from the shared placement rule. The squared horizontal errors use half weight fore-aft and full weight laterally. The event cost includes predicted pitch, roll and joint angles. It leaves the force and swing constraints intact. A soft target cannot enforce actual ground contact or prevent drift after parking. In new Fortress traces, `--footprint` also compares the incoming joints' raw NMPC positions with the controller commands immediately before a diagonal change.

In five matched 250 Hz flat Fortress replays on 2026-12-23, placement RMS fell at mid-support and after parking, but the 99th percentile of the controller-side torque request step rose in every segment. Hardware impact and stability remain unverified.

With legacy horizontal swing shaping enabled, `rear_touchdown_backshift_m=0.030` moves each rear touchdown target 30 mm backward along the predicted landing heading latched at lift-off. The quintic offset starts at zero and is applied once, independently of the mid-swing policy refresh. Total rear horizontal deviation from the current policy is capped at 30 mm. Limits and tracking errors can reduce the displacement. Set it to zero for the original targets. At a direct diagonal change, the corrected rear leg blends back to the stance joint reference over 40 ms. Front foot targets, swing height and standing angles are unchanged.

With `posture_recovery`, a new Trot request requires 100 ms of confirmed stance with absolute pitch at most 8°, estimated rear knee clearance at least 80 mm and combined front QP load at least 20% of body weight. Normal stick intent and dwell still apply. A failed check keeps active stance. After intentional unloading begins, the controller still checks pitch and rear knee clearance. Monitor `stance_start_check` and `stance_front_qp_ratio`.

With stop height recovery enabled, confirmed parking and 40 ms of quiet support establish a four-foot reference independent of lift and leveling requests. The controller monitors all six pairwise distances against this footprint. A change of 10 mm for 80 ms, or 20 mm after 40 ms of warning, brakes horizontal recentering. A quiet 200 ms within 6 mm clears the drift state. The joint targets yield at a bounded rate beyond 0.15 rad of tracking error without moving the stored anchors. The existing one-time replan for weak front support and at least 30 mm of sag remains available. Common translation of all feet is unobservable from their pairwise distances. The next gait or departure from stance releases the hold.

After confirmed parking the controller captures a fresh fore-aft hold target. A forward footprint error above 75 mm together with front QP load below 25% of body weight for 60 ms requests planted recovery. With valid anchors and 5–25% front load, a lagging body can receive up to 0.20 m/s² of forward correction, without adding it to the position hold. Joint tracking errors from 0.08 to 0.18 rad progressively slow the reference. Check `stance_support_recovery` and `wbc_lift_status`. The simulation-only `parked_recovery_trial` doubles the 20 mm/s and 30 mm travel limits and adds bounded height and pitch feedback during quiet, planted parking. It defaults to off.

With transfer and posture recovery enabled, independently of walking placement, `park_in_place` collects two new diagonal swings after the command reaches zero. The exit dwell runs concurrently. The feet target their nominal positions relative to the predicted base heading within the existing 25 mm correction limit. A new command can cancel this before stance is requested. Protective braking skips extra swings. The default 0.75 s deadline for requesting stance never authorizes contact. During an attitude warning, a lagging priority foot can use up to 5 mm of additional search inside the existing descent limits if both returning feet are unloaded and the old diagonal is consistent.

Parallel motor IO normally allows 3.25 ms for a recovery round. Fully queued hip or thigh replies require a validated round within 4 ms, reserving 300 µs per remaining motor. Only fully queued final replies on all affected ports qualify for a single nonblocking read within 5.5 ms of the request and validation within 6 ms of round start. Missing or invalid feedback and motor errors still disable motion.

The hardware wrapper `run_dog.sh` enables `posture_recovery` through `trot_stop_recovery:=true`. The final 100 ms of a stopping swing can lower the common joint reference by up to 11.5 mm at the foot, fading near the support plane. Transfer requires four qualified feet, at least 85% of body weight in total and 2% per foot in the WBC solution, roll and pitch within 0.25 rad and angular speed within 0.35 rad/s for 12 ms. A stalled priority leg may receive bounded thigh and calf tracking assistance during parking only. A delayed priority foot or a sustained load deficit triggers redistribution among qualified supports, subject to force caps and slew limits. Contact geometry and forces are estimates. An unsupported foot cannot be made load bearing by changing the reference alone.

Quiet stance height baselines are capped at the nominal target. Tilt and tilt rate trigger early slowdown or braking, with the forward speed floor suspended until stable stance. Rightward starts mirror the first diagonal of leftward starts when lateral motion dominates. A running gait keeps its phase. NMPC uses pitch and roll weights of 1600 and 900 and WBC penalizes changes in established support torque with a residual multiplier of 2.0. In Trot with motor-side PD and a zero prediction horizon, the sampled thigh budget reserves 3 N·m. It scales FF, Kp and Kd together above 20.7 N·m and cannot guarantee the torque at delayed execution. Straight reverse stops use 1.30 m/s². Other joystick releases use 0.65 m/s² for translation and 2.0 rad/s² for yaw. The controller brakes from the submitted reference.

Each default 250 ms diagonal support phase leads into 50 ms of four-foot support. WBC opens incoming normal-force caps over the first 40 ms and tightens outgoing caps over the last 40 ms. It redistributes missing vertical load subject to per-foot bounds. The base task uses the QP joint accelerations. The 12 ms feedforward transition applies only to direct diagonal exchanges without overlap or a force ramp. All profiles use a 320 mm nominal body height and feet 20 mm behind the thigh axes. They share bounded fore-aft recovery after stand-up and confirmed parking. Turn slowdown now uses estimated height, absolute roll and rear knee clearance in all profiles. Following confirmed parking, a quiet stance uses measured kinematics and the model COM to distribute body weight with zero roll and pitch moments. The target respects per-foot bounds and changes at up to 250 N/s per component. The default profile is `baseline`. The opt-in choices are `load_transfer` (60 ms overlap, 48 ms ramp and joint velocity differencing), `wbc_smooth` (60 ms overlap and 48 ms ramp with QP joint accelerations), `compliant` (also reduces MPC Kp by 10%) and `optimized` (100 ms reverse neutral re-arm). See the [replay instructions](#复现实验) for isolated Fortress comparisons. All are experimental. Solver forces are estimates and simulated effort is a request. Hardware walking remains unverified.

[切换中文](#中文)

This ROS 2 Humble package provides model-based quadruped velocity control with OCS2 SQP NMPC and weighted whole-body QP control. Hardware and simulation share the controller core but use different actuator interfaces. RL policies and the removed precision-footstep runtime are outside this repository. Development and merges target `RC2027`.

Shared YAML defaults are **250 Hz** controller/WBC, **50 Hz** NMPC with two runtime solver threads, a **0.60 s** Standing Trot cycle with 350 ms of stance (58.3%) and 250 ms of swing per leg, **0.10 m** planned swing height with zero vertical speed at scheduled touchdown, and a **0.32 m** nominal base-origin height. PD stand-up and settling use joint-side Kp **200/200/200** on hardware and **66/66/99** in Fortress, with Kd **1.2**. MPC_STANCE and TROT use Kp **38.4/38.4/57.6** on hardware and in Fortress, with Kd **2.2**. Hardware and Fortress use WBC contact-force tracking weights of **0.40** vertically and **0.01** tangentially. The sampled torque budget can scale the gains. The nominal-height acceleration correction is capped at **2.5 m/s²** on hardware and **2.0 m/s²** in Fortress. With event2joy, the left stick controls translation and the right stick controls yaw. The stick commands ±1.0 m/s fore-aft, ±0.8 m/s laterally and ±3.1415 rad/s in yaw. On hardware with Trot armed, pushing past the deadband with both translation axes below 0.03 m/s and no yaw requests stepping in place. Centering the sticks allows parking. Each translation axis has an 8% deadband and an independent travel threshold. Hardware thresholds correspond to 10.76% fore-aft and 11.45% lateral deflection. The normal Trot exit dwell is 0.75 s on hardware. Fortress retains 0.20 m/s and 0.30 s. Yaw remains independent. A fresh `/cmd_vel` can take over when centered. Its forward, reverse, lateral and yaw limits remain 3.0, 1.0, ±0.3 m/s and ±3.0 rad/s. Braking and safety limits can take the reference below the stick thresholds.

PD stand-up targets the nominal joint angles directly. Under load, it relies on position error to generate holding torque.

Releasing the stick before the first diagonal cancels a pending start. A diagonal already in effect still goes through landing and load transfer. Hardware enables `wbc_stance_fore_aft_hold` for the initial quiet stance after PD handoff. It requires 200 ms of quiet support and consistent relative motion from at least three feet. The heading correction uses a 6 mm deadband, at most 10 mm of additional position error and a 0.30 m/s² acceleration cap. The first step clears the anchor. Monitor `gait_last_start_cancel_ros_s` and `wbc_stance_forward_correction_mps2` in diagnostics.

Short encoder speed spikes reduce confidence in the pre-step support plane. Large motion or inconsistent geometry invalidates it. The additional mild-slope landing check requires corroboration from both returning feet. Contact and load remain model estimates without independent foot sensors.

NMPC produces time-indexed states and inputs: normalized centroidal momentum, base pose, joint positions, contact forces and joint velocities. WBC combines these references with measured state to optimize generalized accelerations, contact forces and feedforward joint torques under dynamics/contact/torque constraints. Motor-side PD adds position and velocity feedback. The default sampled budget does not guarantee delayed execution stays below nominal total torque; joint position/velocity references are not yet strictly integrable.

The pinned OCS2 SQP passes dynamics, costs and equalities to HPIPM. By default, `mpc_use_friction_cone_cost` adds a relaxed friction-cone barrier for each support foot (coefficient 0.5, `mu=0.1`, `delta=0.25`). Disabling it restores the ordinary inequality collection, which only contributes violation statistics here. The soft cost can still produce negative normal forces. With the cost enabled, WBC references are projected onto the current support, normal bounds and friction pyramid. Raw policy forces remain available for comparison. WBC retains its own hard constraints and torque protection.

After reverse braking, confirmed support can trigger an anchored lift independently of the optional neutral interlock. With the optional neutral interlock disabled, 240 ms of quiet four-foot support can restore reverse at up to 0.20 m/s when the height deficit is within 9 mm of the captured baseline and 15 mm of nominal, and rear calf requests are below 75% of their limits. Full release requires 80 ms of quiet, supported stance within 5 mm of the captured height or higher, with rear calf requests below 90% of their limits. A held reverse stick may restart motion after recovery. Release it to stay parked.

During transfer, tilt and angular speed can request earlier load redistribution on accepted supports. Near the 8 mm plane threshold, the controller accepts up to 8.5 mm only after 120 ms of stable plane, slow foot, joint residual and QP probe evidence. A stalled leg with at least 60 ms of tracking assist has an additional check for a positive gap of up to 12 mm. This needs 200 ms of stable tripod geometry, three independently supported peers, low foot speeds, joint residuals and model probe load. Loss of evidence resets the timer. The subsequent load ramp and four-leg checks remain mandatory. These model estimates do not measure ground reaction forces.

The optional stop transfer fades in new supporting feet using their kinematic consistency with the existing diagonal. After a confirmed four-foot stop, height recovery or a pitch or roll error of at least 1° for 300 ms can start anchored recovery. The tilt-only request clears after both axes stay within 0.5° for 400 ms. With quiet, geometrically consistent support, the controller holds all four foot anchors and heading while recovering height and leveling the body. Lateral recentering starts at a sustained 15 mm offset and stops within 5 mm, with a 30 mm per-stance budget and 25 mm/s speed limit. Straight walking can correct a common lateral bias by up to 10 mm per swing. Attitude warnings permit bounded acceleration after 80 ms of improvement. The yaw cap follows the worst height, roll or knee clearance margin between 0.40 and 1.20 rad/s. WBC and motor PD share the bounded joint trajectory. Each tilt axis is limited to 0.08 rad/s and 0.30 rad/s² with braking distance reserved at a 0.04 rad tracking lead. A positive `wbc_max_contact_force_feedback_az_mps2` enables projection and bounds the summed vertical feedback correction. Active settings are in the controller YAML.

During walking and stance, `local_support_plane_slope_xy` combines recent loaded foot pairs. `local_support_plane_gap_m` uses a fresh height origin from current supports. Low load, slipping and missed contact exclude feet from fitting. At transfer entry the gradient still requires agreement from both returning feet. In confirmed parking a corroborated weak front leg within 10 mm of the surface can lower the forward error threshold to 60 mm and receive a bounded equilibrium target of up to 5% of weight if deficient. A sustained tracking error of 0.16–0.24 rad for 80 ms can start `rejoining` from the stationary footprint, retaining joint and travel limits. The controller then limits height and tilt lead to 6 mm and 0.018 rad.

The contact observer compares pre-correction IMU and joint kinematics to the stationary-foot assumption. Diagnostics use FR, FL, RR, RL order. Check `contact_evidence_valid` first. The `contact_evidence_state` codes are 0 unknown, 1 swing, 2 possible early contact, 3 consistent motion, 4 possible missed landing, 5 possible slip, 6 possible unloading and 7 stop transfer pending. The four event counters preserve brief episodes between diagnostic messages. Calf effort minus modeled gravity is an uncalibrated low-speed cue only. It cannot establish ground reaction force. With `estimator_contact_velocity_weighting` enabled, sustained velocity discrepancies with a stable peer can increase the affected velocity observation covariance up to fourfold. The observer never assigns supporting legs to the WBC or bypasses transfer and safety checks.

Fortress defaults to a **100 Hz IMU**, **5 ms additional command delay**, and equal calf friction **Fc=0.45 N·m, B=0.0175 N·m·s/rad**. These are assumed simulation parameters, not identified hardware values. Its default profile derives a **5 ms** planned-contact confidence delay with a **10 ms** ramp; custom controller files preserve their own values unless explicitly overridden. Attitude prediction and spherical-foot rolling estimation are disabled by default. There are no sole contact sensors; planned contact and estimated contact are not measured ground reaction forces.

From the repository root, use `scripts/run_fortress.sh` under this package with `gui:=true`; the Chinese simulation section provides the full keyboard and build commands. This simulation entry does not open hardware ports. The Classic Gazebo scripts follow a different actuator path and must not be labeled Fortress motor-PD tests.

The [2026-11-15 visual showcase](../../docs/validation/simulation-showcase-20261115.json) used the historical 1000/50 Hz configuration with **20 ms additional delay**. It ran sequential 20 s forward phases at 0.5 and 1.0 m/s followed by 30 s standing in one fresh world. Both script checks passed; final-2-second actual speeds were **0.5193 and 0.9609 m/s**. Mean motion height was approximately **0.335 m**. At 1.0 m/s, one delayed FF+PD request reached **24.119 N·m**, above the thigh's **23.7 N·m nominal limit** but below the **26.07 N·m guard**. The strict nominal total-torque budget therefore failed. Body oscillation, drift and motion-height error remain; this single demonstration does not establish repeatability or hardware movement acceptance.

Earlier [16-case tuning comparisons](../../docs/validation/wbc-weight-rolling-20261115.json) did not produce a balanced replacement for the shared defaults. Historical 500 Hz and lower-PD records retain their original configurations and failures. No hardware locomotion or onboard real-time deadline acceptance is claimed.

Current hardware work is restricted to zero-torque, zero-gain communication and IMU checks. `run_dog.sh` can automatically execute nonzero startup alignment and is not a zero-output check. Diagnostics publish at about 10 Hz; timing P99 uses 512 samples. Simulation trace is prohibited on hardware. The standalone [timing tool](../../tools/run_timing_identification.py) now records zero-command parallel IO, isolated estimator/NMPC/WBC computation, and receive-only IMU consumption. On 2026-11-16, IO and IO-plus-compute P99 were 1.77 and 3.05 ms, exceeding the 1 ms budget. It does not measure production ROS callback timing, internal sensor filtering, or motor application/physical response; SDK effort and torque-constant conventions remain uncalibrated. See the [hardware guide](../../docs/hardware.md).

Run Dog / `run_real.sh` also records selected existing sensor, joint, command, diagnostic, mode, contact-plan, odometry, TF and model topics to `log/rosbag/latest/bag` in this workspace, without increasing publisher rates. While recording, new data goes to the sibling `.recording/bag`. After an interruption the recorder tries to recover persisted SQLite data on exit or next start. Recovered bags require controller diagnostics and carry a `.recovered` marker. The latest unverified interruption is kept separately in `interrupted/bag`. A verified, nonempty bag rotates into `latest/bag`, with the two older recordings in `previous-1/bag` and `previous-2/bag`. Each run keeps the first and newest seven 64 MiB splits, approximately 512 MiB plus write-boundary overhead. Long runs lose intermediate segments. Disable with `record_bag:=false` or change the directory with `bag_directory:=/absolute/path/latest`. Direct `ros2 launch` without `CUSTOM_DOG_ROSBAG_DIR` defaults to `~/.ros/custom_dog/rosbag/latest/bag`; a topic is recorded only when its publisher exists.

See [December 25 replay results](../../docs/rosbag-validation-20261225.md) for offline tracking offsets and IMU-only export. After sourcing the workspace, run `python3 tools/analyze_control_recording.py --output log/analysis/control-summary.json` offline from the workspace root. With no input path it selects the most recently modified recording from the project bag and ROS launch-log locations. It also accepts an explicit bag directory or the initial `control-diagnostics.jsonl` with its retained segments. It reports sampled joint tracking, modeled FF + PD requests, and the first recorded fault. For bench measurements with independently calibrated joint-side torque, [fit_calf_friction.py](../../tools/fit_calf_friction.py) estimates each calf’s Coulomb and viscous friction from bidirectional constant-speed trials and validates the estimates on held-out data.

To compare WBC acceleration tasks on the same inputs, set `CUSTOM_DOG_WBC_REPLAY=1` with cycle tracing enabled. The extra `wbc_replay.*.bin` stream captures diagonal support and the four-foot overlap leading into the next diagonal, including velocity history, contact motion weights and torque bounds. Build the offline tool with `cmake --build build/custom_dog_control --target replay_wbc`, source the workspace environment and run `python3 tools/replay_wbc.py /path/to/cycle-trace/wbc_replay.*.bin`. Replay checks the recorded feedforward torques before reporting the alternatives.

After a completed lie-down, release and hold LT+A to stand. A single slightly over-flexed calf near the calibrated pose can enter `STAND_RECOVERY` for up to 350 ms. Releasing the button cancels recovery.

Real launches also default to `cycle_trace:=true`: bounded native binary streams in this run's ROS log directory, `cycle-trace/`, follow each actual controller update/read (normally 250 Hz with Run Dog). At startup and on normal launch exit, the same ROS log root retains the three newest nonempty real runs of closed, recognized binary traces. Text logs, diagnostics and simulation data are preserved. The traces capture policy sequence and old/new nominal references at the same query time, interpolation nodes, WBC/QP and modeled PD, final interface FF/P/D, and the subsequent `read()`'s final 17-byte SDK packets/16-byte receive buffers and host timestamps. The local controller manager samples update/write ROS timestamps separately. Join by the retained monotonic write time in the unique controller-end/next-start interval and verify all five command fields; never use row number or nearest ROS timestamp. Preallocated producer queues feed background writers; full queues drop records with counters. Each stream retains the first and newest three 64 MiB splits, about 256 MiB. On the first FAULT or aborted alignment, controller and hardware traces freeze after up to 500 more samples each. They stay frozen through a reset in the same launch. Rosbag recording continues independently. IO failure disables only tracing; `cycle_trace:=false` disables it explicitly. Analyze with `python3 tools/analyze_cycle_trace.py --trace-dir /run/log/cycle-trace --output /analysis/output` from the workspace root. Missing records/unclean files are reported. Host SDK timestamps do not measure motor execution, and reconstructed FF+PD is a software request rather than measured torque; no motion acceptance is implied.

Two operator standing attempts that evening faulted during the initial handoff because of stale policies. The triggering policy age and threshold are now retained. Direct hardware launch and desktop Run Dog both default to 250/50 Hz. The policy age limit is 40 ms. In MPC_STANCE and TROT, a single invalid WBC solve triggers FAULT. Sustained standing on hardware still needs validation. Effective parameters are saved beside each launch log as `real-controllers.yaml`.
