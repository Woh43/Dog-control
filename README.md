# Dog-control · NMPC + WBC

**简体中文** | [English](README_EN.md)

ROS 2 Humble 四足机器人模型式运控工作区，维护状态估计、OCS2 NMPC、Weighted WBC、Gazebo Fortress 仿真及 Unitree 电机／FDILink IMU 接口。目标平台为 Ubuntu 22.04 ARM64 的 Orange Pi 5 Plus / RK3588，也支持已配置依赖的桌面开发环境。

当前开发及合并目标是 **`RC2027` / `origin/RC2027`**。精准落足和对应 `qr_*` 包已移除；RL 训练、策略和部署属于独立的 `himloco_custom_dog`。当前配置核对于 **2026-11-23**。下文分别列出 11 月 15 日的仿真展示和 11 月 16 日的延迟对照。

## 当前配置

配置以 [controllers.yaml](src/custom_dog_control/config/controllers.yaml)、[task.info](src/custom_dog_control/config/nmpc/task.info) 和对应 launch 为准。

| 项目 | 当前默认值／含义 |
| --- | --- |
| Fortress 和真机的主控／WBC、NMPC | 250 Hz / 50 Hz，NMPC 使用两个求解线程 |
| 桌面 Run Dog | 主控／WBC 250 Hz、NMPC 50 Hz，默认关闭 RViz；显式参数可覆盖 |
| Trot | 完整周期 0.40 s；每次对角摆动 0.20 s；四足支撑重叠默认 0 |
| 规划抬脚高度 | 0.10 m；实际足端净空仍需测量，短摆动会触发规划器幅值缩放 |
| 名义高度 | 地面到 `base` 原点 0.34 m，不是机身底面净空 |
| PD 起身／起身稳定 | 髋／大腿／小腿 Kp = 66/66/99 N·m/rad；Kd = 1.2 N·m·s/rad |
| MPC_STANCE／TROT 关节 PD | 髋／大腿／小腿 Kp = 38.4/38.4/57.6 N·m/rad；Kd = 2.2 N·m·s/rad |
| WBC 任务空间 PD | 摆足 500/45；机身高度 80/15；姿态 yaw/pitch/roll Kp = 150/100/100、Kd = 30/20/20 |
| WBC 任务残差乘数 | 摆足 100、机身加速度 1、接触力 0.01；不能直接按数值比解释任务重要性 |
| NMPC 主要权重 | 归一化前向线动量 `Q(0,0)=100`，高度 `Q(8,8)=2000`；完整 Q/R 见 task 文件 |
| 公共速度限制 | 前后 ±1.0 m/s，侧向 ±0.6 m/s，偏航 ±3.0 rad/s。真机与默认 Fortress 共用 |
| 模型与传动 | 15.15 kg；电机内部减速比 6.33，小腿总减速比 12.66；关节名义力矩上限 23.7/23.7/45 N·m |
| 当前仿真非理想因素 | 100 Hz IMU；额外命令延迟 5 ms；四条小腿统一附加库仑摩擦 0.45 N·m、黏性系数 0.0175 N·m·s/rad；髋／大腿附加摩擦为 0 |

250 Hz 主控的周期预算为 4 ms，真机仍有偶发超期。仿真额外 5 ms 延迟之外还有一个外环周期及物理步相位；这些延迟与摩擦数值尚未经过真机辨识。默认 Fortress profile 的计划接触信任延后／渐变时间为 5／10 ms，自定义 `controllers_file` 保留文件值，除非显式覆盖。仿真和真机默认关闭姿态前推；球足滚动估计补偿默认半径为 0。

当前还保留关节目标速度变化率限制 400 rad/s²、名义高度加速度修正上限 2 m/s² 和横向参考位置误差上限 0.04 m。窗口力矩预算、固定总力矩执行、名义关节参考及关节加速度耦合决策均为默认关闭的实验选项。

## 算法与模型

控制链路为：IMU／关节反馈 → 运动学状态估计 → NMPC 状态／输入策略 → Weighted WBC → `q_des、dq_des、tau_ff、Kp、Kd` → 电机侧 FF＋PD。

NMPC 规划质心动量、机身／关节状态、接触力及关节速度；WBC 根据当前反馈和接触计划求解刚体动力学、支撑足、摩擦锥、关节／力矩约束下的任务优化。默认主机边界按当前反馈计算 `abs(tau_ff)+Kp*abs(q_des-q)+Kd*abs(dq_des-dq)`，共同缩放 FF 和两项增益；这不保证延迟执行及两个主机采样之间的总请求力矩始终不越限。

机器人只有 IMU 与关节反馈，没有足底接触传感器。接触计划、接触估计、NMPC 接触力和仿真 effort 均不能标成实测足底力。真机 SDK 回报扭矩的物理含义与标定仍需核实。

完整模型由本地 [custom_dog_description](src/custom_dog_description/README.md) 提供，含三份 URDF、17 个 STL 和来源记录，不需要相邻 RL 仓库或旧模型 underlay。15.15 kg 包含 1.30084 kg 电池修正；电池尺寸未知，其本体惯量仍按点质量近似。详细实现见 [控制包 README](src/custom_dog_control/README.md) 和 [架构文档](docs/architecture.md)。

## 构建与仿真

在仓库根目录执行。首次安装 OCS2、SDK 和系统依赖见 [安装说明](docs/setup.md)；固定版本见 [依赖锁定文件](src/custom_dog_control/config/dependencies.lock.yaml)。

```bash
# 仅构建，不启动节点、不打开电机串口；需要已配置 Unitree SDK。
src/custom_dog_control/scripts/build_real.sh

# 查看真机入口参数，不启动控制。
src/custom_dog_control/scripts/run_real.sh --show-args

# 原生 Gazebo Fortress 可视化仿真；去掉 gui:=true 则默认无界面。
src/custom_dog_control/scripts/run_fortress.sh gui:=true
```

默认 Fortress 使用电机侧 PD 模型、关闭真值反馈，并使用上表的额外延迟与摩擦。真值仅用于独立评估。首次 CppAD 模型生成可能需要数分钟；等待 `CppAD models ready` 和控制器激活。缓存按模型、配置和 ABI 指纹保存在 `.cache/cppad`。

仿真保持运行时，可在使用相同 `ROS_DOMAIN_ID`、`IGN_PARTITION` 的另一终端运行低速检查；同一实例只运行一个发指令的测试：

```bash
source src/custom_dog_control/scripts/env.sh
python3 src/custom_dog_control/scripts/simulation_fortress_test.py \
  --output log/fortress-check.json
```

该脚本会向仿真实例请求起身、前进、停车和恢复，必须与真机 ROS 域隔离。速度扫描可在公共上限内选取测试值。参数覆盖、速度扫描和 Gazebo Classic 历史入口见 [控制包 README](src/custom_dog_control/README.md)。

## 最近验证与不足

2026-11-16 将默认额外延迟及配套计划接触信任延后改为 5 ms，并使用相同源码、库和输入配置补跑 20 ms 对照。两组均完成 0.5／1.0 m/s 各 20 秒及最后 30 秒站立，未记录名义力矩越限。1 m/s 下，5 ms 的横滚峰峰值为 2.08°（20 ms 为 4.48°），摆动足机身坐标 FK 误差 RMS 为 6.52 mm（13.60 mm）；平均高度却升至 0.3461 m，仍有偏差。0.5 m/s 的高度波动也增大，不能称为所有指标均改善。详见[5／20 ms 对照记录](docs/validation/delay5-comparison-20261116.json)。每个条件仅一次顺序测试，尚非重复性验收。

**2026-11-15 可视化展示**使用一个新世界，顺序执行前进 0.5、1.0 m/s，各 20 秒，最后站立 30 秒。它不是两档速度各自独立的新世界重复实验。记录期间代码、库及输入配置指纹保持不变；没有真机 IO。

| 指标 | 目标 0.5 m/s | 目标 1.0 m/s |
| --- | --- | --- |
| 实际机身前向速度，末 2 秒均值 | 0.519 m/s | 0.961 m/s |
| 实际高度，第 6～20 秒均值 | 0.33479 m | 0.33512 m |
| 横滚／俯仰峰峰值，第 6～20 秒 | 1.65° / 1.63° | 4.24° / 2.61° |
| 高度峰峰值，第 6～20 秒 | 5.04 mm | 10.70 mm |
| 20 秒横向位移，按起始航向计算 | 0.0156 m | 0.1264 m |
| 延迟执行 FF＋PD 请求力矩峰值 | 15.534 N·m，RR 大腿 | 24.119 N·m，FL 大腿 |

两档脚本检查均通过、无 FAULT，最后站立高度 0.340062～0.340090 m；但 **1.0 m/s 出现一个关节样本超过 23.7 N·m 名义上限，严格总力矩预算未通过**，未达到 26.07 N·m 保护门限。这里的力矩是仿真请求，不是实测电机输出。横滚主要以 2.5 Hz 摆动，高度／俯仰主要以 5 Hz 波动，机身平顺性仍需改善；频率与步态一致不能独立证明根因。完整方法、指标和原始文件指纹见 [本次展示摘要](docs/validation/simulation-showcase-20261115.json)。

此前 16 个独立世界的权重／PD／滚动补偿对照中，14 个 ±1 m/s 用例未通过侧偏检查，3 个候选出现名义力矩越限，未采纳新权重或 PD；滚动补偿也未获得整体更优结果，仍默认关闭。详见 [对照证据](docs/validation/wbc-weight-rolling-20261115.json)。单次展示通过不覆盖这些失败，也不证明全方向、复杂地面、重复性、板载实时期限或真机运动能力。

上述 5／20 ms 对照和可视化展示使用历史 1000／50 Hz 配置。500／50 Hz、250／20 Hz 和旧 PD、旧高度的结果也按各自的测试配置解读。历史索引见 [执行边界复核](docs/validation/execution-budget-consistency-20261115.md)、[验证基线](docs/validation-baselines.md)及各 [验证报告](docs/validation/)。

## 真机入口与日志

当前真机检查范围是零力矩、零增益通信和 IMU 数据检查；构建、离线求解、伪终端测试或通信成功均不等于承重运动验收。已有用户起身与站立日志不能替代当前配置的正式验证，详见 [真机说明及历史问题](docs/hardware.md)。

11 月 16 日的板载优化试验中，WBC 热启动结果与冷启动一致，但未见明显提速；CPU 布局候选将整轮 P99 降至约 2.06–2.19 ms，仍有策略过龄，未部署。新增 NMPC 节点分项定位与 500 Hz 纯 IO 检查，见[优化验证](docs/validation/control-optimization-20261116.json)。

11 月 16 日晚间两次操作者站立记录都在首次交接中因策略过期进入 FAULT（进入 MPC_STANCE 后约 1.585／0.140 秒），未进入 Trot。控制器会锁存故障当周期的时效数据。当前真机默认 250／50 Hz，采用新策略后的年龄上限为 40 ms，运动阶段一次 WBC 求解无效即进入 FAULT。持续站立仍待验证，详见[站立故障处理](docs/hardware.md#2026-11-16站立交接策略超时与处理入口)。

桌面 **Run Dog** 实际调用控制包的 `scripts/run_dog.sh`，频率继承公共 250／50 Hz 配置，默认关闭 RViz，并保留约 0.9 秒的小力矩预对位；用户显式参数可覆盖这些默认值。预对位在 START 前可以产生非零力矩，不能把该入口当作零输出通信探针。直接 `run_real.sh` 默认关闭预对位和 RViz；两种入口的确认参数区别见真机说明。

| 既有手柄操作 | 行为 |
| --- | --- |
| START | 被动状态采集编码器零点；启用预对位时须先等完成，再新按 START；不自动起身 |
| LT+A / LT+X | 标定有效后请求起身／站立；已站立后使能行走，仍需有效速度输入 |
| LT+B / LT+Y | 被动／故障复位；软件急停并锁存 FAULT |
| 左摇杆前后／右摇杆左右／左摇杆左右 | 前后／侧移／偏航速度；回中保持站立 |

默认真机入口把约 10 Hz 的诊断写入本次 ROS 日志目录的 `control-diagnostics.jsonl`，与 `launch.log` 同目录。每段最多 16 MiB，保留初始段及最近三个分段；`record_diagnostics:=false` 可关闭。记录的控制器请求不一定是最终电机报文。

周期及 IO 分位数来自最近 512 次控制采样。`io_period_ms` 表示整轮主机 SDK 收发耗时。真机默认另存逐控制周期的 `cycle-trace/`，包含主机时间戳与最终 SDK 报文，可用于分析 10 Hz 诊断容易漏掉的换相和力矩请求峰值。[日志字段与离线分析方法](src/custom_dog_control/README.md#日志辨识与测试)

## 系统辨识与控制优化

### 已有数据能回答什么

| 数据来源 | 已有结果 | 对控制的用途与边界 |
| --- | --- | --- |
| 整机质量与传动 | 实物总质量 15.15 kg，裸 CAD 质量 13.84916 kg，差额 1.30084 kg 按电池计入躯干。髋／大腿减速比 6.33，小腿含额外 2:1 齿轮，总比 12.66。 | 已用于重力模型和关节／电机侧换算。电池按点质量建模，四足支撑力来自模型计算，实物质心和各脚载荷仍待测量。[电池模型](docs/battery-model-validation-20261102.md) · [传动映射](docs/legacy-calibration-compatibility-20261102.md) |
| 板载调度与电机通信 | 11 月 16 日两次各 30 s 的 250／50 Hz 零输出隔离试验中，新策略接收率依次为 **35.63、37.23 Hz**，整轮 P99 为 **3.65、3.59 ms**。逐电机从主机暂存命令到下一次开始 SDK 调用的 P99 为 **2.56–3.11 ms**。早先 1000 Hz 试验的四腿 IO P99 为 1.77 ms，加入隔离控制负载后整轮 P99 为 3.05 ms。 | 对照 4 ms 主控预算，排查偶发超期和策略过龄。探针使用真实串口、全零电机报文和合成站姿，计时止于主机侧。驱动应用命令到关节运动的时延仍未知。[频率对照](docs/validation/control-frequency-candidates-20261116.json) · [时序测量](docs/validation/timing-identification-20261116.json) |
| IMU 与姿态数据 | 真实 IMU／AHRS 各记录 3,035／3,036 帧，设备帧间隔平均约 10 ms（100 Hz）。从主机读到帧至隔离估计器使用，P99 分别为 **10.02／10.96 ms**。 | 可核对 IMU 更新节拍和主机侧数据年龄。设备与主机时钟未同步，姿态内部滤波延迟尚未测得。[IMU 测量](docs/validation/timing-identification-20261116.json) |
| 历史真机起身 | 11 月 10 日一次旧配置起身末段，FR／FL／RR／RL 各腿相对**最终固定目标**的最大关节误差为 **0.158／0.135／0.317／0.383 rad**，估计俯仰约 −8.2°。 | 后腿偏差较大，可作为复核机械零位和带载跟踪的线索。单次记录无法分离零位、载荷、摩擦和输出缩放。当前缺少能复核这次 Trot 症状的真机逐周期记录。[历史起身记录](docs/hardware.md) |

**仿真灵敏度。** 历史 1000／50 Hz 对照中，额外命令延迟和计划触地信任延后一起从 20 ms 改为 5 ms。在 1 m/s 指令下，摆动足机身系运动学跟踪误差 RMS 从 **13.60 mm** 降至 **6.52 mm**。每种条件各一个世界，两项设置同步变化。当前 Fortress 的 5 ms 和各小腿统一的库仑摩擦 **0.45 N·m**、黏滞系数 **0.0175 N·m·s/rad** 都是仿真假设，尚待真机辨识。[延迟与足端误差对照](docs/validation/delay5-comparison-20261116.json)

11 月 23 日从上述记录离线提取了四条小腿目标角与反馈角在 **2.5 Hz 步态基频**的相位差。在 1 m/s 的第 12～20 秒留出段，四腿相位差折算的滞后范围为 **3.09–3.52 ms**（5 ms 设置）和 **7.53–9.92 ms**（20 ms 设置）。该指标包含 PD、前馈与接触的共同作用，只描述这一频率的闭环跟踪。本机 `log/analysis/speed-and-id-20261123-*/` 中的 `dog_existing_phase_gain.json` 保存逐腿结果，`results.json` 和六个独立的 250／50 Hz 仿真 bag 可用来对照实际机身运动，原始日志仅在本机保留。

### 后续辨识的收益排序

针对当前“站立可用，Trot 时腿在动但机身难以前进”的现象，按定位问题的能力、采集成本和结果能否用于控制排序。工作区可以直接离线读取已保存的日志或 rosbag。

| 优先级 | 怎样采集、得到什么 | 怎样优化控制 |
| --- | --- | --- |
| 1 · Trot 换相与关节跟踪 | 对同一次操作者记录，按腿对齐计划支撑相位、最终 SDK 指令和关节反馈，统计摆动／支撑时的关节误差、闭环跟踪滞后和 FF＋PD 请求缩放。配上带时间基准和地面刻度的视频，才可量出实际触地相对计划的偏差（ms）、支撑滑移（mm）和独立机身速度。 | 参考在换相时跳变，先查 NMPC→WBC→关节目标。目标连续且有力矩余量，才对跟踪差的关节比较 PD。若实际触地系统性偏晚，可据此验证估计器的接触信任延后与渐入时间。现有参数对四腿共用。[逐周期分析器](tools/analyze_cycle_trace.py) |
| 2 · 逐腿零位与小腿回差 | 用已知角度夹具或外部量角器，在多个姿态从正、反方向重复到位，对比编码器换算角与实际关节输出角，得到各关节固定偏差、重复性和换向回差（°）。 | 修正 START 标定姿态或机械装配后，重新对照四足几何高度。若偏差随换向改变，优先处理齿轮／连杆间隙。此项可在无负载、零输出下进行。[标定与坐标换算](docs/legacy-calibration-compatibility-20261102.md) |
| 3 · 输出力矩标定与四条小腿摩擦 | 先用已知力臂和载荷校验关节侧力矩的符号和比例，核实 0.63895 N·m/A 所指轴侧和电流定义。再在台架去除重力及夹具负载，四条小腿分别做正反向、各至少两档匀速的重复记录。由专用 rosbag 拟合每腿的库仑摩擦 Fc（N·m）和黏滞系数 B（N·m·s/rad），用留出试验报告误差及正反向残差。 | 先把四组系数填入仿真的逐关节摩擦配置。若能复现腿间偏差，再评估把有幅值限制的摩擦前馈纳入总力矩预算。现有拟合器描述运动摩擦，起动阻力需另测。普通行走包里的 SDK effort 缺少关节输出侧标定。[小腿摩擦拟合器](tools/fit_calf_friction.py) |
| 4 · 电机执行延迟与响应 | 在独立台架用小幅阶跃或扫频，对齐最终命令与同步的输出轴角度／速度，记录增益和负载，估计闭环响应时间、带宽和每腿差异。要拆出驱动内部延迟，还需同步的命令应用标记或电流响应测量。 | 用相同输入、输出边界复现实验，校准仿真额外延迟和执行器响应，再比较 PD 阻尼与延迟下的力矩余量。仿真已有一个外环周期及物理步相位，直接叠加整段实测滞后会重复计时。[仿真执行器参数](src/custom_dog_control/README.md) |
| 5 · 机身载荷分布 | 若校正腿几何后仍持续前高后低，在水平地面用四台秤同步称重，记录足点位置，用多次摆位复核各足静载和整机水平质心。 | 修正 URDF 中的负载位置，再比较 NMPC 重力支撑分配和 WBC 俯仰跟踪。水平静态称重只能约束质心的水平投影，质心高度和转动惯量需要其他试验。[现有质量模型](docs/battery-model-validation-20261102.md) |

**一份记录怎么用。** 有 rosbag 或 `control-diagnostics.jsonl` 时，先提取模式、关节跟踪误差和首个 FAULT。若要分析单次换相，保留同一次运行的 `cycle-trace/`、最终参数 `real-controllers.yaml` 和同步视频。调整前后用同一指令、地面和载荷，重复比较**独立测得的机身速度和高度波动、按腿的足端误差、总力矩请求峰值及缩放比例**。总请求是软件计算量，实际输出力矩需独立标定。[日志离线分析器](tools/analyze_control_recording.py) · [完整用法](src/custom_dog_control/README.md#日志辨识与测试)

## 包、依赖与检查

包目录见 [src/README.md](src/README.md)，依赖工作区见 [external/README.md](external/README.md)。`src/unitree_guide` 只作历史参考并由 `COLCON_IGNORE` 排除，当前电机接口是 [IOSDK.cpp](src/custom_dog_control/src/hardware/IOSDK.cpp)。上游源码、作者与许可证按固定来源保留；生成的依赖工作区、构建产物和大规模日志不提交。

```bash
source src/custom_dog_control/scripts/env.sh
colcon test --packages-select custom_dog_control custom_dog_description \
  --event-handlers console_direct+
colcon test-result --verbose
```

最近算法回归的 26 组 CTest 结果见上述验证记录，不等于本次文档更新又执行了这些测试。待解决项包括延迟执行总力矩预算、机身平顺性、足端及速度跟踪、真实传动／力矩标定，以及板载实时与真机运动验收。
