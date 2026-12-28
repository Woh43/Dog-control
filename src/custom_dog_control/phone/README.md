# DogPad · iPhone 双摇杆遥控

[中文](#准备) | [English](#english)

左杆控制平移，右杆控制转向。中央展示原始 URDF 的静态站姿和实时机身估计速度，左上角显示控制模式。底部的 Stance、Trot、Passive 对应实体手柄 LT+A、LT+X、LT+B。右上角可请求标定，急停键独立保留。

## 准备

桌面 Run Dog 启动时优先选择可读的 Xbox 兼容手柄，否则使用 Dog 热点和 `https://192.168.78.1:8443/`。两种模式都默认启动预对位，可能在手机连接前产生非零力矩。启动前确保机器人有支撑、人员远离关节并能使用物理急停。手机模式只接收 `/phone_joy`，不回退到 `/joy` 或 `/cmd_vel`。实体手柄与手机之间切换前先停稳、卸力并退出原控制进程。手机模式下可选下列链路。首次操作先关闭真机控制器、断开电机电源，用 `--monitor` 检查输入。

| 场景 | 手机 | 控制机 |
| --- | --- | --- |
| 同一局域网 | Safari 访问控制机的 HTTPS 页面，选“局域网” | `--transport lan --lan-host 192.168.1.23` |
| 仅蓝牙 | [Bluefy](https://bluefy.app/guide.html) 打开可信 HTTPS 静态页面，选“蓝牙” | `--transport ble`，手机桥的默认值 |
| 两种都可选 | 在 Bluefy 打开控制机的 HTTPS 页面，顶部切换 | `--transport both --lan-host 192.168.1.23`，需先分别完成配对 |

下文 IP 仅为示例，换成运行手机桥的电脑或机器人的固定私网 IPv4。指令在手机端通过 WebSocket 或 BLE 发送，手机无需安装 ROS。不要向公网暴露端口、转发 ROS 网络或同时运行两个发布桥。

## 局域网首次配置

控制机需安装 `python3-aiohttp`，自动生成证书还需 `python3-cryptography`。Ubuntu 可用 `sudo apt install python3-aiohttp python3-cryptography`。若使用工作区独立 Python 环境，在工作区根目录执行下方命令。已创建时只需在运行手机桥的终端激活。构建时无需激活。

```bash
# 可选，用系统 ROS 的 Python 创建隔离环境。需要 uv
uv venv --system-site-packages --python /usr/bin/python3 build/dogpad-venv
uv pip install --python build/dogpad-venv/bin/python3 aiohttp==3.14.5
source build/dogpad-venv/bin/activate
```

首次生成证书和配对密钥，再启动监视器。生成脚本遇到已有文件会拒绝覆盖。

```bash
python3 src/custom_dog_control/scripts/setup_phone_lan.py 192.168.1.23
python3 src/custom_dog_control/scripts/phone_gamepad.py --monitor --transport lan --lan-host 192.168.1.23
```

1. 目录在 `~/.config/custom_dog_control/phone-lan/`。仅将公开证书 `dogpad-ca.cer` 通过可信渠道传给自己的 iPhone，核对生成时显示的 SHA-256 指纹。私钥 `server.key` 保留在控制机。签发用的 CA 私钥不会保存。
2. 按 [Apple 证书信任说明](https://support.apple.com/zh-cn/102390) 安装描述文件，在“设置 → 通用 → 关于本机 → 证书信任设置”中仅信任核对过的 DogPad 证书。停用后删除该描述文件。也可自备对该 IP 有效的 `server.crt` 和权限为 600 的 `server.key`，用 `setup_phone_lan.py 192.168.1.23 --token-only` 只生成密钥。
3. 同一可信网络下，打开 `https://192.168.1.23:8443/`，允许访问本地网络。确认地址正确、证书通过验证，点“局域网 → 连接”，在控制机本地查看 `pairing.txt`，输入其中的配对密钥。不要把密钥放到网址、录屏或日志里。网页只把密钥提交给同源的 `/pad`，不会将它保存在浏览器本地存储。默认端口可用 `--lan-port` 指定。
4. `--monitor` 只打印输入，不启用 ROS。此时速度显示横线，模型显示站姿预览。完成按键和断线检查后 Ctrl+C 退出。若访问不到，检查同网段、AP 客户端隔离、防火墙和证书对应的 IP。IP 更改或证书到期后需重新配置。要撤销密钥，先停桥，移走旧 `pairing.txt` 后运行 `--token-only` 并重新连接。

如果控制机同时连接路由器并提供热点，可按 IP 分开保管证书和配对密钥。例如首次为热点配置时执行

```bash
python3 src/custom_dog_control/scripts/setup_phone_lan.py 192.168.78.1 \
  --config-dir ~/.config/custom_dog_control/phone-lan/192.168.78.1
```

手机桥按绑定 IP 优先使用 `phone-lan/<IP>/` 下的整套文件。未配置对应目录时沿用 `phone-lan/`。换手机时连接同一热点，核对并安装热点的公开证书，使用该目录中的配对密钥，无需重新生成证书。

## 蓝牙首次配对

控制机需支持 BLE 外设广播、BlueZ、`python3-dbus` 和 `python3-gi`，默认适配器为 `hci0`。在 iPhone 使用 [Bluefy](https://apps.apple.com/cn/app/bluefy-web-ble-browser/id1492822055)。可以先用局域网监视模式加载页面，等站姿图加载完成后再断开局域网会话、关闭监视器并在页面选蓝牙。蓝牙独立使用时，也可将以下静态文件按相同目录结构放在自己控制的可信 HTTPS 站点。页面加载后，蓝牙控制与反馈不依赖 Wi-Fi。若需离线使用请先打开页面，刷新或浏览器回收页面后需要重新加载。

```text
index.html
pad.css
pad.js
viewer/stand.png
viewer/alerts.png
```

内置局域网服务和独立静态站点均只需要这五个页面文件。更新时请同步部署手机桥和页面，并重新加载手机浏览器。

1. 在控制机准备 BlueZ 配对代理。需要命令行代理时，在一个终端进入 `bluetoothctl`，依次执行 `agent DisplayYesNo`、`default-agent`、`pairable on`，保留这个终端。另一个终端运行

   ```bash
   python3 src/custom_dog_control/scripts/phone_gamepad.py --enroll
   ```

2. 在 Bluefy 页面点“蓝牙 → 连接”，选择 `DogPad`。首次加密中位写入会请求系统配对。核对目标设备和双方显示的配对信息，仅确认自己的手机。首次写入若被系统中断，完成配对后重新连接。此模式只接收中位，端侧不会自动授权任何地址。
3. 核对终端 `Paired identity` 和 `bluetoothctl info 地址` 中的配对记录。使用配对后 BlueZ 识别的设备地址，不能使用扫描到的临时地址。在配对终端执行 `pairable off`，手机点断开，Ctrl+C 退出配对桥。保存**一个**获准的地址，再运行监视器。

   ```bash
   mkdir -p ~/.config/custom_dog_control
   read -r -p '输入核对后的手机地址 AA:BB:CC:DD:EE:FF 格式 ' phone
   printf '%s\n' "$phone" > ~/.config/custom_dog_control/phone.address
   python3 src/custom_dog_control/scripts/phone_gamepad.py --monitor
   ```

4. 重新连接，检查 START、A、X、B 和软急停的按键索引分别为 7、0、2、1、3。X 后向前、向左、逆时针的轴 1、0、3 分别为负。验证松手、锁屏、失联和重新连接，确保不恢复旧方向。检查结束后断开并退出监视器。撤销授权可在控制进程关闭后删除上述地址文件并解除 BlueZ 配对。

## 先在 Fortress 测试

按[控制包说明](../README.md)构建后，在没有真机节点、录包回放或其他发布者的独立 ROS 域中运行。两个终端使用同一个未占用的域号，以下以 45 为例。

```bash
# 终端一，仅仿真
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=45
src/custom_dog_control/scripts/run_fortress.sh gui:=true phone_gamepad:=true
```

```bash
# 终端二，在同一台仿真机，以已配置的局域网为例
source src/custom_dog_control/scripts/env.sh
# 使用上述独立环境时，在这里再执行 source build/dogpad-venv/bin/activate
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=45
ros2 run custom_dog_control phone_gamepad.py --publish --transport lan --lan-host 192.168.1.23
```

页面显示 **仿真 · 点按** 时，标定、Stance、Trot、Passive 单击生效。**真机 · 长按** 使用下表的确认时间。软件急停始终立即发送。控制对象来自控制器诊断，识别后若发生变化或反馈失效则断开重连。请更新手机页面及手机桥，勿混用两个项目的蓝牙服务、密钥或页面。

识别到控制器后，Trot 仅在 MPC_STANCE 或 MPC_TROT 可请求。收到 `trot_enabled=true` 后才解锁摇杆，等待时发送零速度，超过 1.2 s 未确认则重新锁定。撤销使能或报错也会锁定。已使能但未推杆时，控制器仍可显示站立。旧版无控制对象信息和监视模式继续使用长按与本地使能，无法确认控制器状态。

| 操作 | 效果 |
| --- | --- |
| 连接后保持回中约 0.5 s | 解锁模式按钮，摇杆仍锁住 |
| 左上角 Logs | 松开双杆后查看最近的故障、警告和恢复记录。若摇杆已启用，打开日志会锁定并请求回中。关闭后需要重新长按 Trot 才能继续输入 |
| 趴姿下长按右上角「标定」1 s | 请求标定 |
| 长按 Stance 0.7 s | 在允许的状态下起身，或请求停车并取消行走使能 |
| 站稳后长按 Trot 0.7 s | 请求行走使能，开启页面摇杆 |
| 左摇杆、右摇杆 | 平移、转向。松开相应摇杆即回中。固定 100% 量程，按推杆幅度连续输入 |
| 两杆回中、锁定摇杆 | 回中按控制器的正常制动路径停车。锁定后再动需长按 Trot |
| 长按 Passive 1.2 s | 按当前状态请求趴下或复位故障，请先停稳 |
| 点软件急停 | 请求 LT+Y，依赖通信、ROS 和控制器可用，不能替代独立物理急停 |

蓝牙和局域网始终使用完整摇杆行程，重新连接后也保持全量程。单轴满杆时，按当前手柄配置，`vx` 请求为 ±1.0 m/s，`vy` 为 ±0.8 m/s，`wz` 为 ±3.1415 rad/s。半杆发送 50% 的原始行程，控制器仍应用 8% 死区、速度门槛、加减速与组合运动限制。上述满杆请求值不代表已通过真机验收的运动速度。Trot 使能后，平移输入超过死区、两轴均低于门槛且无转向时可触发原地踏步。真机门槛为 0.03 m/s，Fortress 为 0.20 m/s。按钮高亮来自控制器的模式反馈。“已启用”表示本地允许输入，切换是否完成以实际动作和控制器反馈为准。

## Logs 与电机通信告警

- 蓝牙和局域网共用一份控制器诊断。桥在发布模式下读取 `/nmpc_wbc_controller/diagnostics`，只传故障类别、异常关节和电机错误码等少量字段。监视模式不接入 ROS。
- 左上角的 Logs 红点表示有新记录。窗口保留本页最近 12 条，连续相同状态只记一次。时间为手机首次收到该事件的本地时间。刷新页面会清空列表。首次 FAULT 原因在锁存期间置顶，例如「右后髋电机通信超时」。后续告警单独显示。恢复通信不会自动复位 FAULT。
- 通信异常时，原始 URDF 站姿图中对应的髋、大腿或小腿标红。若只有全局报警，无法定位具体关节，页面只显示文字。通信恢复即清除实时红色。若控制器仍锁存该故障，打开 Logs 可回看标有「故障时」的红色位置。诊断过期或断开连接时不再标红。姿态、力矩、急停等其他故障只记录文字。
- 诊断快照约 10 Hz，超过 0.5 s 未更新即失效。桥短暂缓存最近一次警告，方便较慢的蓝牙轮询看到。短事件仍可能漏记。需要完整排查时请保留录包和主控日志。

## 显示与性能

- `vx`、`vy`、`wz` 分别为 `/odom` 机身坐标系估计的纵向速度、横向速度和偏航角速度，正向为前、左、逆时针。单位为 m/s、m/s、rad/s。控制模式来自 `/nmpc_wbc_controller/control_mode`。速度或模式 0.5 s 未更新会独立失效，速度缺失显示横线。
- 中间显示[按原始 URDF 和网格离线渲染的站姿图](viewer/README.md)。页面不读取关节角、不下载 STL，手机无需 WebGL。图像始终固定，不能用来判断机器人的姿态或触地状况。
- 若整机电池管理系统在 `/battery_state` 发布 [sensor_msgs/msg/BatteryState](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/BatteryState.msg)，且 `present=true`、`percentage` 在 0 到 1 之间，左下角显示电池图标与电量百分比。0% 有效。电量缺失、无效或 5 s 内未更新时，左下角留空。
- Orange Pi 的板载供电和时钟电池不能提供整机剩余电量。请确认该话题的发布者对应机器人动力电池。录包已包含可选的 `/battery_state` 话题。桥不会根据供电电压估算百分比，也不读取手机电量。可在板端用 `ros2 topic info /battery_state -v` 和 `ros2 topic echo /battery_state --once` 核对。
- 局域网约 12 Hz 回传 JSON。蓝牙在指令写入应答后读取 20 字节反馈，最快约 5 Hz。速度量化步长为 0.001。B4 沿用 B3 的 20 字节布局，最近警告掩码低 12 位标识关节，第 12～13 位表示控制对象（1 仿真、2 真机），第 14 位表示 Trot 使能。B3 帧包含故障和警告，第 9 字节为 0–100 的电量或 255（未知）。仍可读旧版 B2 电量和 B1 速度帧。读取失败或过慢时本次会话停止轮询，指令看门狗继续生效。

## 真机入口和失联行为

真机选择参数是 `joy_source:=phone`，由 real.launch.py 自行启动一份手机桥。追加参数 `phone_transport:=lan phone_lan_host:=192.168.1.23` 选择局域网，`phone_transport:=both` 同时提供两种入口且仍需传入地址。端口用 `phone_lan_port:=8443`。不指定时只使用蓝牙。沿用原有 Run Dog 停车恢复配置时可使用 `trot_stop_recovery:=true`。不额外启动发布桥，勿将含 `/phone_joy` 的录包回放到控制域。默认 `joy_source:=event` 保持实体手柄路径。独立急停及真机标定检查见[真机说明](../../../docs/hardware.md)。本次只做软件与仿真验证，尚未做实机蓝牙配对和运动验收。

- 两种链路共用一个控制权。切换链路会断开旧会话，需重新连接、回中、长按 Trot。先停稳再切换。连接成功本身不会标定、起身或恢复上次运动。
- 摇杆数值发生变化时尽快发出，连续变化的普通指令在局域网至少相隔 20 ms，蓝牙至少相隔 25 ms。无变化时心跳和模式按键重复的目标间隔仍为 50 ms。一次只等一个应答，在等待期间只保留最新摇杆值。松杆和软件急停优先发送，已经开始的蓝牙操作仍须等其结束。
- 局域网发送缓冲已有积压时丢弃当次遥测，下次读取最新值。蓝牙按写入和上次读取耗时估算剩余时间，摇杆连续变化或通信变慢时会推迟回读。此时速度和日志可能暂时停止更新。
- LAN / BLE 按钮显示最近 250 ms 内的最慢确认，包含当前仍在等待的写入。达到 100 ms 显示红色，低于 100 ms 显示绿色，缺数据为横线。不会额外发探测包，也不改超时阈值。
- Logs 中的「链路往返 P95」取当前会话最近最多 40 次已完成的指令应答，忽略首次配对，打开窗口时每约 0.5 s 刷新。局域网计到桥端应答返回，蓝牙计到 GATT 写入确认。此数值不包含发送前等待、主控首次消费或机械响应，也不计未完成和超时的请求。打开 Logs 会锁定已启用的摇杆，停稳后再查看。
- 失焦、切后台、写失败或长时间无应答时锁定。接收端按单调时钟检查 180 ms 无新帧超时，约 10 ms 检查一次，发现断连或超时后只发一次中位，随后停止发布。控制器另有 200 ms Joy 新鲜度检查。这些时间是输入失效判定时间，机身实际停稳还需要制动及步态交接。
- 机器人端使用 [BlueZ GATT](https://bluez.readthedocs.io/en/latest/gatt-api/) 加密读写，校验 [BlueZ 连接和配对身份](https://bluez.readthedocs.io/en/latest/device-api/)、帧长度、轴范围、序号和动作顺序。新会话只允许从序号 0 的中位开始，正常运动必须再收到 X。已授权手机的软件急停优先。专用 ROS 话题用于隔离控制路径，不能阻挡同域恶意发布者，须隔离 ROS 网络。
- 机器人在运动时若通信中断，必须观察实际制动结果，不能依赖手机重新连接来紧急制动。低电量或后台限频会使控制中断。避免同时运行两份桥。

## 实现与检查

2026-12-26 桌面 Chromium 对照中，每组注入 92 次离散摇杆变化，间隔 72–113 ms。下表从页面输入事件开始计时，包含发送前等待。两组均收到了全部 92 次变化对应的应答。

| 链路 | 输入到发出 P95，优化前 → 后 | 输入到应答 P95，优化前 → 后 |
| --- | ---: | ---: |
| 同机 HTTPS/WSS 回环，桥向隔离的 ROS 2 测试话题发布 | 47.9 → 0.2 ms | 48.6 → 1.4 ms |
| 模拟 BLE，写入等待 10 ms、回读等待 14 ms | 39.4 → 14.2 ms | 49.5 → 24.2 ms |

同一测试中，局域网发出后等待应答的 P95 为 1.0 → 1.1 ms，主要收益来自减少页面排队。上述结果没有测量实体 iPhone、Orange Pi、真实无线信道或电机响应。250 Hz 控制器每 4 ms 读取最新 Joy，原有运动参考普通更新间隔约 50 ms，松杆或保护制动约 20 ms，归零时立即提交。起步确认和速度斜坡仍然生效。

遥控界面采用黑白灰配色，模型保留 URDF 声明的原始材质。离线渲染工具复用 [urdf-loader](https://github.com/gkjohnson/urdf-loaders) 和 Three.js，触摸、授权与失联逻辑沿用项目自己的控制协议。浏览器离线检查见[查看器说明](viewer/README.md)。

已用桌面浏览器在本机 HTTPS/WSS 回环连接到独立 Fortress 仿真，验证起身、前进、松杆停车、倒车、断开和重连锁定。蓝牙检查使用模拟 GATT 和私有 D-Bus。尚未验证实体 iPhone、实际无线网络、板载并发负载或真机运动。

## English

Identified simulations use single taps. Hardware keeps hold-to-confirm. The current bridge reports the controller target and Trot enable bit via LAN or BLE B4. The sticks stay centered until confirmation. The link badge shows the slowest acknowledgment over 250 ms including outstanding writes. Unknown legacy peers retain the long-press local controls.

The top-left Logs button shows up to 12 recent Chinese alerts, timestamped on receipt. Opening it locks enabled sticks after release. Hold Trot again to resume. The first fault remains pinned while latched. Red overlays mark current communication failures. With Logs open, the label 故障时 identifies the original fault location after recovery. Stale telemetry clears overlays. This display can miss short events.

Changed stick values are coalesced, with minimum gaps of 20 ms on LAN and 25 ms on BLE for normal edits. Heartbeat and repeated button frames still target 50 ms. Release and stop requests take priority after any outstanding operation. Feedback may skip updates to avoid queuing behind a slow link. Logs reports the 95th percentile of up to 40 recent write acknowledgments after pairing. It excludes waiting before transmission, timeouts and physical response.

The optional iPhone pad shows a static rendering of the original URDF and live base-frame velocity estimates from `/odom`. Left translates and right turns. There is no runtime mesh download or joint stream. LAN sends up to 12 updates/s and BLE polls at up to 5 Hz. Both transports use the full stick range, including after reconnecting. Partial travel remains proportional, and the controller still applies its deadband and safety limits. A valid robot `/battery_state` with a present battery and a 0–1 charge fraction appears at the lower left for up to five seconds. Without it, that corner stays blank. Missing speeds show dashes.

- **LAN** requires python3-aiohttp and python3-cryptography for certificate setup. Substitute your stable private IPv4 address in the setup and monitor commands above. Verify the printed fingerprint and transfer only the public `dogpad-ca.cer` to the iPhone. Follow [Apple’s certificate trust guide](https://support.apple.com/en-us/102390) and remove the profile after use. Visit the robot’s trusted HTTPS page on port 8443 in Safari, choose LAN, and enter the private local pairing secret from `~/.config/custom_dog_control/phone-lan/pairing.txt`. No public exposure. For separate hotspot and LAN certificates, use `--config-dir ~/.config/custom_dog_control/phone-lan/<IP>` during setup, replacing `<IP>` with the bind address. The bridge uses the complete matching profile when present and the original directory otherwise.
- **BLE** requires a peripheral-capable BlueZ adapter, python3-dbus, python3-gi, and [Bluefy](https://bluefy.app/guide.html) on iPhone. Use the same page or serve the five static files listed above over trusted HTTPS. With motors disconnected, use `--enroll` and verify the paired BlueZ identity before saving one address in `~/.config/custom_dog_control/phone.address`. Test with `--monitor`. Neither mode starts ROS. To switch in the page, provision both and run one bridge with `--transport both --lan-host 192.168.1.23`.

Fortress accepts `phone_gamepad:=true` and a separate `--publish` bridge in an isolated simulation domain. Hardware uses `joy_source:=phone` with `phone_transport:=ble`, `lan` or `both`. LAN requires `phone_lan_host:=192.168.1.23`. Desktop Run Dog selects the Dog hotspot if it finds no Xbox-compatible controller. Startup alignment is enabled for either input and can apply torque before the phone connects. In phone mode the launch starts its own bridge and listens only to `/phone_joy`. Hold the top-right 标定 button for one second to calibrate, Stance to stand or park, Trot to enable walking, Passive to lie down or reset a fault. Releasing the sticks requests zero velocity. Disconnection or a 180 ms gap disarms the bridge and emits neutral once. The controller has a separate 200 ms input timeout. Reconnect centered and explicitly re-enable. Keep an independent physical emergency stop. Local browser and simulation checks do not validate the iPhone, real wireless latency, SBC load or robot motion.
