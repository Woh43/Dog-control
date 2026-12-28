# 离线闭环调参和录包分析

**简体中文** | [English](#english)

以 `93c59ae` 为基线。只运行仿真或离线分析，不启动真机驱动，不自动部署参数。真机标定、关节限位、通信保护和控制算法保持原样。

## 安装与复现

在仓库根目录使用已构建的 Humble 工作区。先按项目说明构建仿真控制器，确认安装空间与源码一致。MuJoCo 仿真器单独编译，普通 colcon 构建和板端运行无需安装它。以下命令使用 Ubuntu 22.04 系统 Python、ROS、SciPy 和独立虚拟环境。

```bash
uv venv --system-site-packages --python /usr/bin/python3 build/tune-env
uv pip install --python build/tune-env/bin/python -r tools/tuning/requirements.txt
tools/tuning/run.sh build
tools/tuning/run.sh test_tuning
```

每次指定新的目录。建议先串行执行。脚本默认使用本机 ROS 域 100，启动前检查域内节点，Gazebo 使用独立分区。并行时从 `--domain` 起依次占用 `--workers` 个域，允许 80～120。不要与真机或其他实验共用域。

```bash
run=tools/tuning/run.sh
out=log/tune-$(date +%Y%m%d-%H%M%S)
"$run" bags "$out/bags"
"$run" tune "$out/gz" --layers pd wbc --population 4 --generations 1
"$run" tune "$out/mj" --engine mujoco --layers pd mpc --population 6 --generations 2
"$run" tune "$out/check" --start "$out/mj/candidate.json" --cross \
  --validate short side mixed --holdout 0 17 --imu "$out/bags/imu.npz"
"$run" tune "$out/history" --start "$out/mj/candidate.json" --cross \
  --validate "$out/bags/input" --holdout 0 --imu "$out/bags/imu.npz"
"$run" report "$out/trials.csv" "$out/gz" "$out/mj" "$out/check" "$out/history"
```

- 两次搜索独立从基线开始。添加 `--start 路径/candidate.json` 可继承候选参数。仅验证时，编号 0 为原始配置，1 为候选。某层没有合格改进时沿用上一层，空字典表示保留默认。
- `short` 为倒车、停车、前进、停车，速度为 ±0.30 m/s。`side` 为左右横移各 0.30 m/s。`mixed` 同时改变平移与偏航。`side_right` 将横移顺序反过来，区分方向差异和首次起步效应。四组都要求停车再起步。训练默认只用 `short`，扩大搜索可加 `--scenarios short side mixed --seeds 0 3`。验证应保留独立工况或扰动种子。
- `bags` 自动校验三份 12 月 25 日存档，临时解压后读取全部分片，写出模式、首个故障、关节误差和时移，另从已知静止窗口提取 IMU 残差，从第三包故障前导出 5,877 帧无按键摇杆。反馈由仿真生成，末尾回中由测试器合成。旧包内没有有效倒车和正常停车，无法据此验收这两项。
- 对新包执行 `"$run" bags "$out/new" --bag /path/to/bag`。若要封存手柄输入，追加 `--joy bag_0.db3 起始纳秒 结束纳秒`，选择单个分片内无按键的旧布局 Joy 消息头时间窗口。运行日志可直接用 `python3 tools/analyze_control_recording.py 文件.jsonl` 分析。历史闭环时移含传动和控制响应，不作为纯电机延迟。
- 每次试验落盘独立的 `task.info`、`controllers.yaml`、`motor.json`、控制跟踪、物理真值与 `metrics.json`。汇总见 `summary.json`。验证的 `validation.json` 中任一个 `null` 代表该组有失败，验证命令返回非零。跨引擎比较要看分项和失败记录，不凭综合分部署。报告命令从原始轨迹重新评分，保留原始文件。
- 单次试验的高频 CSV 与传感器重采样文件可能占用数十 MB。实验目录放在被 Git 忽略的 `log/`，不提交。

## 对齐范围与评分

[trial.py](../tools/tuning/trial.py) 调用 [real.launch.py](../src/custom_dog_control/launch/real.launch.py) 的同一个参数合并函数，使用手柄模式和 `run_dog` 的停车恢复选项。Raibert、水平平滑、250/50 Hz、0.60 s、每半周期 50 ms 重叠、0.10 m 抬脚、0.32 m 名义高度均保留。只在实验副本中选择仿真接口、仿真时间、趴姿保持、跟踪和有确定单位的模拟 effort 检查。真值仅供评分。原有普通 Fortress 启动方式仍保留自身默认值。

[MuJoCo 适配器](../tools/tuning/native/main.cpp) 用 pluginlib 加载已安装的 NmpcWbcController，按名称绑定模拟关节接口。物理步长 1 ms，4 ms 交换一次命令，异步 NMPC 以仿真观测推进。使用与 Fortress 相同的点足 URDF 惯量及碰撞几何，只模拟平地和地面对机器人接触。没有为小腿凭空添加二次减速，模型工作在关节侧。两引擎的接触求解、传感器采样相位和调度有差别。

- 电机使用相同的 C++ 预算函数及 FF＋PD 计算。保留一拍等待与额外延迟，五元组命令一起延迟，逐物理步按当前关节状态计算 PD 与摩擦。种子 0 为额外 5 ms、髋和大腿零附加摩擦、小腿 0.45 N·m 和 0.0175 N·m·s/rad。其他种子在 3、4、6、7 ms 中抽取额外延迟，独立扰动各小腿两项摩擦 ±25%。同种子配对。未辨识的假设不代表真机实测，不模拟温度降额、间隙、电流环或总线断流。
- 默认理想 IMU 为 200 Hz。加 `--imu` 后，两边使用相同的静止残差块和约 400 Hz 惯性、200 Hz 姿态更新。额外延迟和 IMU 频率均为实验配置，不保证等于当前板端。
- [参数白名单](../tools/tuning/parameters.py) 支持 `pd`、`wbc`、`mpc`、`transfer` 四层。依次可调运动关节增益，摆腿 PD 与机身、法向力和支撑力矩连续性权重，Q 的水平动量、高度、俯仰、横滚及整体 R 倍率，最后是重叠时间及承重斜坡比例。CMA-ES 在有界对数空间搜索，默认随机种子 93。保护参数不在搜索空间。
- [评分](../tools/tuning/score.py) 第二版越低越好，按下表加权求和。速度用物理世界系速度转航向系，偏航误差乘 0.25 m 后合并。目标取手柄映射后、控制器内部减速前的请求。各段速度为后半段均值，停车为回中后 1.5 s 内相对回中位置的最大平面位移。
- 足端误差取关节目标与关节反馈正运动学的差。足心下穿离地 28 mm 的下降速度 P95 是落地冲击的代理量，足球半径 26 mm。后膝记录关节中心离地高度。没有实测足底力。全程峰值含起身。另在输入时刻开启 1 kHz 物理步运动峰值统计，每 100 ms 写出累计峰值、时间和关节编号。最后一条统计要求覆盖回中后至少 1 s，结束时不足 100 ms 的尾段可能漏峰。保留 250 Hz 运动采样值供旧记录复算，旧记录没有物理步运动峰值时该列留空。
- FAULT、无效 WBC、未停稳、缺失遥测、关节越界、峰值大于 100%、膝关节中心低于 40 mm 或机身低于 0.24 m 等情况淘汰。持续至少 0.75 s 的指令段要求后半段速度投影达到请求的 35%。这些是离线筛选条件，不是真机安全认证。合格组按均值 70% 加最差 10% 样本均值 30% 排序，尾部样本数向上取整。
- `physics_s` 和 `controller_s` 为 MuJoCo 物理步与 C++ update 累计墙钟时间，不含异步求解线程。另报约 10 Hz 诊断快照的求解 P95 和策略序号变化率。Gazebo 世界按 0.5 倍时钟，MuJoCo 约实时，墙钟差异不能直接解释为物理引擎速度差。

## 多场景联合优化

```bash
# 继续使用上面的 run 和 out
"$run" tune "$out/joint" --engine mujoco --layers joint --workers 3 \
  --population 5 --generations 1 --scenarios short side side_right mixed \
  --seeds 0 --imu "$out/bags/imu.npz"
"$run" tune "$out/paired" --cross --start "$out/joint/challenger.json" \
  --validate short side side_right mixed --holdout 17 --workers 3 --imu "$out/bags/imu.npz"
# 另做半实时复测，对齐两引擎的墙钟节奏
"$run" tune "$out/matched" --match-clock --cross --scenarios short side side_right \
  --seeds 0 17 --workers 3 --imu "$out/bags/imu.npz"
"$run" report "$out/joint.csv" "$out/joint" "$out/paired"
```

- `joint` 同时搜索小腿 Kp、公共 Kd、WBC 法向力和支撑力矩连续性权重、NMPC 水平动量 Qx/Qy。重叠与承重斜坡保持输入配置。单层搜索仍可用。`challenger.json` 是通过筛选的最佳新样本，即使没超过基线也会保存供对照。`candidate.json` 仅在训练分更低时更新。两者都不写回控制器。
- 摇杆按仿真时钟在 `6160 + (seed % 3) × 100` ms 开始。两边先正常完成起身和稳定等待，错过窗口超过 16 ms 判失败。起步等待仍计入跟踪误差。`first_step_s` 是输入至首次对角支撑策略的时间，非实测触地时刻。种子同时改变起步相位和动力学扰动，不能把种子差异单独归因于摩擦或延迟。加 `--match-clock` 可让 MuJoCo 以 Fortress 的 0.5 倍墙钟节奏运行，物理步长和控制频率不变。MuJoCo 在 IMU 采样时刷新传感器状态，避免引用前一物理步的数据。
- `mujoco-minus-gazebo.json` 按候选编号、场景和种子给出两引擎的有符号差，含每段速度、倒车停车、后膝高度、承重和力矩，失败组保留错误。查看绝对差时也要比较每个引擎相对基线的方向。
- 只有调参工具设置 `CUSTOM_DOG_TUNING_CACHE=1` 且控制器启用仿真时间时才使用独立缓存。只在指纹中忽略 Q 对角索引 0、1、8、10、11，R 的 scaling，swingLegTask 的 kp/kd 和 weight 的 baseAccel 数值。它们由二次代价或 WBC 在运行时加载，实际 task 文件仍保留全部候选数值。URDF、参考、其余 task 内容和编译器标识仍参与哈希。跨进程锁只覆盖同指纹的模型初始化。更改自动微分实现或 ABI 时须更新缓存版本。运行前重新构建控制器、Fortress 插件和 MuJoCo 适配器。
- 调度器优先分发 Gazebo 和较长场景，任务结束释放对应 ROS 域后立即补位，按原编号汇总。最多 4 个进程，按可用逻辑 CPU 数除以 4 取整且至少 1 个。每批 `*-timing.json` 同时记录实际墙钟耗时和各试验耗时之和。出现策略过期应降低并发，保留失败记录。

| 第二版指标 | 评分方式 |
|---|---|
| 速度、机身、足端 | 0.20 × 跟踪 RMSE / 0.15，0.09 × 高度 RMSE / 0.015，0.09 × 倾斜 RMS / 0.05，0.05 × 足端误差 / 0.03，0.06 × 下降速度 P95 / 0.5 |
| 横移对称 | 0.10 × 左右速度幅值差、纵向漂移、镜像偏航误差的归一化均值，尺度分别为 0.03 m/s、0.04 m/s、0.2 rad/s。仅匹配等幅反向纯横移 |
| 停车 | 所有停车中的最大位移与倒车后最大位移各乘 0.10，分别除以 0.10 m。斜向倒车也计入 |
| 承重 | 0.12 × 四项归一化均值。WBC 预测总竖直力相对模型重力的 RMS 偏差、后腿分担 P05 低于 35% 的缺口、停车机身低于 0.31 m 和后膝低于 0.14 m 的缺口，尺度为 20%、15 个百分点、0.02 m、0.05 m。均为离线代理指标 |
| 力矩与功率 | 0.11 × 运动峰值占比 / 0.60，0.04 × 力矩变化率 P99 / 1000，0.04 × 绝对机械功率 / 100。全程峰值超 75% 的部分除以 0.15 后平方再乘 0.10 |

以上归一化尺度是调参偏好，不改变控制器的限幅或 FAULT 逻辑。下方首轮实验沿用旧版评分，不能和新版绝对分数直接比较。

## 换相力矩诊断

`metrics.json` 或 `report` 生成的 CSV 包含 `wbc_transitions`。按实际 WBC 支撑掩码变化分段，在每个边界前后各 20 ms 内统计 12 个关节的最大相邻帧前馈差。记录最差事件的关节编号、前后力矩、相对边界的时刻、该事件在边界本身的跳变、QP 竖直力峰值及其与参考的最大绝对偏差。FR、FL、RR、RL 各按髋、大腿、小腿排列，编号从 0 开始。窗口中有大于 4.5 ms 的采样间隔或首尾不完整时跳过，`covered` 和 `changes` 分别表示覆盖数与总数。这些诊断不更改原评分。电机 1 kHz 运动峰值是延迟执行的 FF＋PD 总请求占上限比例，与 250 Hz 求解器前馈跳变分开比较。

### 复现

```bash
# 在已加载工作区环境的仓库根目录继续使用 run 和 out
cmake --build build/custom_dog_control --target replay_wbc -j2
"$run" tune "$out/trace" --trace-wbc --engine mujoco --scenarios side side_right mixed \
  --seeds 17 5 --workers 3 --imu "$out/bags/imu.npz"
case_dir="$out/trace/validation-0-mujoco-1-17"
python3 tools/replay_wbc.py "$case_dir"/trace/wbc_replay.*.bin --task "$case_dir/task.info" > "$case_dir/original.csv"
python3 tools/replay_wbc.py "$case_dir"/trace/wbc_replay.*.bin --task "$case_dir/task.info" --weight 4 > "$case_dir/continuity.csv"
python3 tools/replay_wbc.py "$case_dir"/trace/wbc_replay.*.bin --task "$case_dir/task.info" --normal-weight 0.65 > "$case_dir/normal.csv"
echo '{"ramp_fraction":0.95}' > "$out/ramp.json"
"$run" tune "$out/ramp" --start "$out/ramp.json" --match-clock --cross \
  --validate side side_right short --holdout 5 --workers 2 --imu "$out/bags/imu.npz"
"$run" report "$out/phase.csv" "$out/trace" "$out/ramp"
```

先用未覆盖权重的回放校验原前馈。当前模型用 `decision=1`。固定输入回放只检验求解器响应。改变接触斜坡会改变求解器输入和接触上界，需重新闭环。记录快照默认关闭，每个试验有独立目录。

### 实验观察

在 7 ms 额外延迟的右移先行样本中，支撑模式 6 → 15 前，右后髋前馈连续两拍达到 23.70 N·m，切换后为 9.08 N·m。对应 WBC 回放序号 2375～2377。固定该组输入将支撑力矩连续性乘子从 2 调至 1 或 4，最大跳变均约 14.62 N·m。法向力乘子从 0.40 增至 0.65，窗口内全腿最大 QP 竖直力从 156.1 降至 147.1 N，最大前馈跳变仍为 14.62 N·m。水平接触力乘子从 0.01 提至 2 的试验仍有 14.39 N·m。竖直力均为模型求解值。

在 [NmpcBackend.cpp](../src/custom_dog_control/src/nmpc/NmpcBackend.cpp) 中，原配置的运动连续性项依赖前后同一稳定支撑模式，过渡时的有限接触上界也会使它退出。因此放大乘子不直接约束此处跨模式的前馈差。四足重叠期还会改变接触运动约束和力分配。仅靠单次峰值不能判定是哪一项主导。

6 ms 额外延迟、分腿摩擦扰动、半实时复验，以下对比 40 ms → 47.5 ms 承重斜坡，四足重叠保持 50 ms。种子 5 也用于前面的基线诊断，未作为独立盲测。两次 Gazebo 基线错过输入时刻，保留失败记录并串行补测。

| 引擎与工况 | 最大换相前馈跳变 N·m | 运动总力矩峰值 |
|---|---:|---:|
| Gazebo 先左后右 | 17.93 → 11.53 | 89.7% → 67.8% |
| MuJoCo 先左后右 | 14.58 → 7.78 | 92.6% → 52.4% |
| Gazebo 先右后左 | 8.00 → 7.85 | 55.8% → 56.2% |
| MuJoCo 先右后左 | 7.22 → 7.47 | 51.5% → 55.8% |
| MuJoCo 倒车停车再前进 | 5.17 → 6.15 | 40.2% → 64.2% |

Gazebo 短程起步等待分别为 748 和 316 ms，不把这组差异归因于参数。横移样本两边均为 748 ms。每个条件只有少量重复，调度波动仍明显。保留原 40 ms，不自动部署。后续可在离线回放中单独比较跨模式时仍承重关节的前馈连续性代价，并检查新增接触、卸载约束和机身任务残差。

## 93c59ae 四足承重交接实验

真机 `real.launch.py` 在生成参数文件前剔除下表四项。即使在公共配置中填入仿真候选值，Run Dog 仍使用原交接策略。

本地实验项在 [controllers.yaml](../src/custom_dog_control/config/controllers.yaml) 中均为 0。未改 Raibert、主控 250 Hz、NMPC 50 Hz、0.60 s 周期、50 ms 重叠、10 cm 抬脚、关节 PD 和保护。参数由 [NmpcBackend.cpp](../src/custom_dog_control/src/nmpc/NmpcBackend.cpp) 在每次求解前设置。

| 仿真参数 | 对应控制器参数 | 测试取值及作用 |
|---|---|---|
| force_rate | wbc_handoff_force_rate_weight | 0.12，代价为当前各支撑足的三轴力与上一有效 QP 解之差的平方乘以权重平方，周期长于 4 ms 时权重乘 4 ms / dt |
| phase_tau | wbc_handoff_torque_weight | 2.0，对四足交接和离开重叠的第一拍补上当前支撑腿的前馈连续性项。原稳定对角连续性保留，不对已起摆关节施加该项 |
| curve | wbc_handoff_curve_blend | 0.65，新对角承重比例按 65% 五次曲线和 35% 原比例混合。在单足上界内保持可行总法向力，尽量维持每对腿内部的力差，必要时减小切向力以满足摩擦锥 |
| preview | wbc_handoff_preview_s | 可选 0.020，交接前在原支撑腿上渐入代价。力矩权重取已有值和渐入值的较大者，本次均为 2.0，提前量只增加了力变化率代价 |

上一帧无效、显式停车承重交接和静态站立不沿用新的跨换相任务。QP 保留已有硬约束。v3 单帧 WBC 记录缺少上次求解的三轴力和交接历史，实验项启用时不支持 `--trace-wbc`，使用整段闭环对照。常规控制 CSV 仍可用。评分新增 `reference`，按模型顺序映射后比较对角支撑期原策略角与下发角，同时记录下发角的差分与相邻两拍下发速度均值之差。该差包含主动摆足整形和速度限制，不能简单归为电机误差。

```bash
run=tools/tuning/run.sh
out=log/handoff-new
"$run" bags "$out/bags"
echo '{"force_rate":0.12,"phase_tau":2.0,"curve":0.65}' > "$out/combined.json"
for engine in mujoco gazebo; do
  "$run" tune "$out/$engine" --engine "$engine" --start "$out/combined.json" \
    --imu "$out/bags/imu.npz" --workers 3 --domain 100 --seeds 17 \
    --scenarios "$out/bags/input" side side_right mixed short
done
"$run" report "$out/paired.csv" "$out/mujoco" "$out/gazebo"
```

### 2026-12-28 闭环结果

第一组用种子 17，额外执行延迟 7 ms。每个引擎分别运行上述五个场景。下表比较全关与三项同时启用，提前量均为零。每场景先对换相窗口的最大单拍前馈差取 P95，再对五场景等权平均。总峰值取五场景最坏运动请求。倒车停车取 short 场景松杆后 1.5 s 内最大水平位移。

| 引擎 | 换相 P95 均值 N·m | 最坏单拍 N·m | 总峰值 | 倒车停车 cm | 再起步后半段平均 vx m/s |
|---|---|---|---|---|---|
| MuJoCo | 8.48 → 6.26 | 17.33 → 13.26 | 88.1% → 82.7% | 8.06 → 7.24 | 0.293 → 0.258 |
| Gazebo Fortress | 6.93 → 4.96 | 12.89 → 6.60 | 71.3% → 59.0% | 7.61 → 7.04 | 0.281 → 0.256 |

- 仅看 12 月 25 日 11:34:47 包的 5877 帧摇杆轴回放，MuJoCo 换相 P95 为 4.18 → 4.97 N·m，Gazebo 为 5.09 → 4.57 N·m。两者 QP 法向力相对 WBC 目标的窗口最大绝对偏差 P95 均变大，分别为 5.04 → 12.83 N 和 4.62 → 12.58 N。使用第一份静止包的 IMU 残差，闭环运动状态和力矩来自仿真，未重现通信掉线。
- MuJoCo 右移先行组中，右前髋在换相前 12 ms 已开始冲高，前一拍到达 23.70 N·m，换相后为 10.44 N·m。该组总峰值从 53.0% 增至 82.7%。加 20 ms 提前量的独立对照仍达 82.7%，对照原配置为 58.7%。同种子异步重复会有差异。两次对照均不足以支持修改默认配置。
- 另做三项单独启用的横移对照，并用种子 5、17（额外延迟 6、7 ms，分腿摩擦也不同）复测单独启用跨换相力矩连续性。后者六个配对工况的换相 P95 均值从 9.50 降到 7.34 N·m，最坏总请求从 85.3% 增到 89.7%。种子 5 的右移先行组中，峰值从 82.7% 增到 89.7%。不建议默认启用。
- 第一次三项组合对照中，录包回放的 NMPC 角度与最终指令差 RMS 在 MuJoCo 约 0.0211 rad，Gazebo 约 0.0194 rad，前后基本相同。关节目标差分与速度参考的残差没有同步改善。
- 12 月 25 日三包的前两包只有 PASSIVE。第三包首次 FAULT 的锁存原因是电机通信失效，关节 6（右后髋）反馈无效，`deadline_exceeded`，该轮 I/O 耗时 49.6462 ms。约 103 ms 后的诊断通信恢复，FAULT 仍锁存。首次非零电机错误码 5 出现在其后 8.282 s，关节 0。诊断不足以区分主机调度停顿、驱动阻塞和线路问题。

## 93c59ae 第二轮对照

固定 0.60 s、10 cm、250/50 Hz 和 Raibert，叠加录包静止 IMU 残差。短程请求为 −0.30 m/s，表中倒车速度是 1.8 s 请求后半段的实际均值，横移峰值为先左后右的整段运动峰值占关节上限的比例。每格为 Gazebo / MuJoCo，同工况单次运行存在波动。

| 基线条件 | 首次对角策略等待 | 倒车速度 m/s | 横移 250 Hz 采样峰值 | 横移 1 kHz 物理峰值 |
|---|---|---|---|---|
| 旧回放 5 ms | 310 / 704 ms | −0.256 / −0.156 | 52.8% / 77.9% | 未记录 |
| 对齐 5 ms | 348 / 348 ms | −0.251 / −0.244 | 49.2% / 50.9% | 53.9% / 54.1% |
| 对齐 5 ms 重复 | 348 / 348 ms | −0.248 / −0.244 | 50.2% / 73.2% | 55.1% / 79.4% |
| 对齐 7 ms，种子 17 | 748 / 748 ms | −0.149 / −0.146 | 53.8% / 90.5% | 56.2% / 90.5% |

倒车速度差显著缩小，但起步等待仍可能很长。横移峰值在同一组配置下重复性有限。种子 17 的 MuJoCo 基线在输入后 5.84 s 左前髋 WBC 前馈达到 −23.7 N·m，左前腿 QP 竖直力在 5.844 s 达约 197 N，下一控制拍进入四足支撑。Gazebo 同时刻约 87 N。两者都是模型计算值。单独将 MuJoCo 地面 solref 和 solimp 设为与足端相同后，横移峰值仍达 93.0%，未采用这项改动。

### 墙钟速度复测

保留 Gazebo 0.5 倍速记录，将 MuJoCo 基线另用 `--match-clock` 跑六次。5 ms 倒车为 −0.244 m/s，7 ms 为 −0.148 m/s。先左后右的 5 ms 运动峰值为 56.2%，Gazebo 复测为 55.1%。先左后右的 7 ms 工况含追加三次复测，MuJoCo 峰值为 60.8%、81.9%、60.0%、61.7%，中位数 61.2%，Gazebo 单次为 56.2%。仅对齐墙钟仍有高峰。快速搜索后应做等速复测并保留最大值，不能从单次波动推断控制器已消除冲击。

### 搜索结果

三进程、五组新参数、一代，四个场景。20 次候选试验墙钟 123.7 s，单项用时之和 343.6 s。训练使用一个 CppAD 指纹，19 次有效候选的模型准备耗时中位数 13.2 ms。独立冷启动约 10.7 s，另一进程的等待计入模型准备时间。一次短程试验因启动前独立等待阶段不足三个诊断样本被淘汰，后续将等待并入原站稳阶段，单独重测基线及该候选均通过。未替换原搜索记录。

训练分 0.8313 → 0.7780。候选为小腿 Kp 66.24、Kd 2.593、法向力权重 0.249、支撑力矩连续性 3.087、Qx/Qy 114.58/23.80。以下 7 ms 独立复验共 16 次均完成。箭头由基线指向候选。

| 指标 | Gazebo | MuJoCo |
|---|---:|---:|
| 四场景分数 | 0.8384 → 0.8451 | 0.9222 → 0.8887 |
| 纯倒车停车距离 | 7.84 → 7.67 cm | 7.65 → 8.93 cm |
| 先左后右速度幅值差 | 0.0179 → 0.0069 m/s | 0.0409 → 0.0320 m/s |
| 先右后左速度幅值差 | 0.0267 → 0.0234 m/s | 0.0270 → 0.0199 m/s |
| 先左后右运动峰值 | 56.2% → 53.3% | 90.5% → 58.5% |
| 先右后左运动峰值 | 54.4% → 55.8% | 53.5% → 81.4% |
| 最低后膝中心高度 | 13.42 → 13.10 cm | 13.29 → 12.74 cm |
| 各场景中最低的后腿 QP 承重占比 P05 | 38.2% → 37.1% | 37.5% → 36.2% |

合并分 0.8914 → 0.8729。横移对称性改善，但不同引擎的倒车停车距离和不同起步方向的力矩峰值出现相反变化，保留原控制器默认值。以上结论限于平地仿真。

## 93c59ae 首轮实验记录（旧版评分）

保留真机基线。下表为同一组 MuJoCo PD＋NMPC 候选在不同输入下的配对结果，每个条件各一次。分数越低越好。两引擎和两种运动合并后的改善无法代表所有分项改善。

| 输入与扰动 | 基线分 | 候选分 | 主要观察 |
|---|---:|---:|---|
| 倒车起停、左右横移，额外 5 ms，静止 IMU 残差 | 0.6137 | 0.5894 | Gazebo 倒车停车 8.0 → 7.8 cm，前进停车 13.1 → 12.3 cm |
| 相同指令，静止 IMU 残差重采样，种子 17，额外 7 ms，各腿摩擦不同 | 0.6395 | 0.6098 | Gazebo 横移峰值从上限的 58.2% 升到 85.3%，MuJoCo 则从 89.2% 降到 60.0% |
| 12 月 25 日摇杆输入，额外 5 ms，静止 IMU 残差 | 0.3681 | 0.3679 | Gazebo 高度标准差约 3.2 → 2.9 mm，MuJoCo 约 3.1 → 2.7 mm，两边跟踪误差略增 |

候选仅供复测。关节 Kp 为 42.39 / 40.55 / 64.10，Kd 为 2.086。Q 的 x、y 归一化线动量为 134.86 / 27.18，高度为 2455.11，pitch / roll 为 1726.79 / 1149.74，R 乘 1.03473。其余使用基线，包含原 WBC 参数。训练场景只有短距离起停，不能推断高速全向运动也有改善。

- Gazebo 独立搜索用 PD、WBC 各一代，每代四组。训练分 0.5898 → 0.5847。另一次独立的 MuJoCo 搜索用 PD、NMPC 各两代，每代六组，训练分 0.6425 → 0.5905。两次都从基线开始。
- 独立的交接实验使用 mixed 和种子 23。重叠从 50 ms 增至 56.12 ms、斜坡约 45.92 ms，MuJoCo 训练分 0.9873 → 0.9237，Gazebo 复验分反而从 0.8819 升到 0.8963。继续保留 50/40 ms。
- 统计覆盖搜索、配对验证和复测共 75 次，未计开发试跑。Gazebo 26 次通过，MuJoCo 45 次通过、4 次策略过期。2 次发生在 NMPC 候选搜索，另 2 次发生在 Gazebo 候选的 MuJoCo 交叉验证，后两项串行复测通过。并行时有同时运行的编译与仿真，无法仅据此确认根因。未修改 40 ms 保护。后续 MuJoCo 去掉了阻塞后加速赶时钟的行为。
- 早期副本继承真机未标定 effort 的开关，评分独立拒绝超过名义力矩的试验。最终副本额外启用仿真 effort 保护，5 ms 标准工况与承重交接在此配置复测。部分早期 Gazebo 试验结束时收到重复 SIGINT，辅助节点在成功完成回放后报退出异常。运行器现先通知启动进程，验收时查看对应的 launch.log。
- 录包基线的 MuJoCo 运行约 33.8 s 仿真时间，物理步累计约 0.47 s，主控 update 累计约 3.81 s，另有异步 NMPC，诊断采样 P95 约 7.47 ms。MuJoCo 搜索中 12 个新 Q/R 配置的模型准备中位耗时 19.41 s，13 个复用缓存的基线与 PD 试验约 0.009 s。当前优先考虑减少重复编译、控制并发，并对左右横移及倒车增加重复试验。所有时间来自桌面主机。

## English

Use the commands above from the built Humble workspace. This simulation-only runner shares Run Dog's configuration merge and the installed C++ controller. It uses a floating-base model derived from the point-foot URDF, isolated ROS domains, bounded CMA-ES and paired disturbance seeds. Use `--layers joint --scenarios short side side_right mixed` for the joint search. The paired report gives signed MuJoCo minus Gazebo deltas. Runtime weight changes reuse a locked, simulation-only CppAD cache. Run `tools/tuning/run.sh tune --help` for options. The experiment directory contains the trial inputs, per-trial metrics, aggregate scores and candidate parameters. A failed validation produces a null score. The tools never deploy gains or start a hardware driver. Foot approach speed is a proxy for landing impact. Delay and friction perturbations are simulation assumptions. Replay provides joystick inputs, while each simulator supplies its own feedback.

The handoff experiments are opt-in. The force-rate term uses the previous accepted QP contact forces. The joint term extends support torque continuity across overlap. A quintic curve redistributes the feasible normal reference between diagonals. Replay v3 lacks this history, so compare full closed-loop trials without `--trace-wbc`. The combined profile reduced average transition jumps but worsened some lateral trials and force-reference errors. The archived communication fault remains a separate issue.
