# Quest 3 双手运动录制与跨灵巧手离线评估

从 MORLA 仓库根目录运行 [bimanual_cli.py](../tools/bimanual_cli.py)。只需一台运行 MORLA-XR 的 Quest 3 和一台电脑。工具接收裸手腕姿和骨架，在本地计算机器人手指目标与指尖位置。采集和回放均不会启动机器人驱动或发送运动指令。

**第一轮建议做一次 90 秒预实验，先比较 XX 和 GG。** X 表示 XHand，G 表示 Gaia Hand 20，首字母代表左手。四组可使用完全相同的原始运动。预实验先确认输入质量、掌轴与误差来源，正式测试再用新片段。

## 在 MORLA Web 里操作

这台 Mac 上双击项目根目录的 [双手实验.command](../双手实验.command) 即可打开工作站。它会优先复用本机已有的新版服务，默认地址为 [双手实验](http://127.0.0.1:8080/#hands)。自行启动服务时保留终端窗口，停止服务前先结束录制。已经在用 MORLA Web 时，直接点击工作站左侧的 **双手实验**。如果更新前已经启动旧版 Web，首次需重启服务并刷新网页。

1. **试用**。选择「合成演示 → 生成演示数据」，可直接查看原始运动。默认已选 XX、GG，点亮 XG、GX 后点击「评估 4 种组合」。合成数据仅用于功能验证。
2. **采集**。按第 2 节设置 Quest，网页选择「引导采集 → UDP 直连 → 开始采集」，在头显开启发送。关注页面上方的准备和开始提示。单段模式支持输入片段名、静止侧和时长。使用已有 ROS 接收节点时应选 ROS 2 旁听。关闭网页不会停止后台任务，重新打开可查看进度。一个服务同一时刻运行一个采集、标定或评估任务。
3. **评估**。引导采集结束会选中整组动作及对应的掌轴标定。也可以在下拉框里选择单段，单独录制张掌时点击「用所选张掌片段建立标定」，再选待评片段及相应标定文件。选择手型并点击评估。调试阶段推荐只用 XX 和 GG。
4. **回放**。右侧选择原始人手、配对回放或误差报告。橙色表示人手，青色表示由 MuJoCo 计算的模型关节链，拖动可旋转，支持缩放、暂停、逐帧、变速及单独显示。超过 5400 帧时对显示抽帧并保留分段边界，评估仍使用全部有效配对。查看完整网格可使用第 5 节的独立 MuJoCo 窗口。
5. **导出**。从网页下载原始 NPZ、评估轨迹、逐帧与汇总 CSV，或打开静态曲线图。文件保存在运行 Web 服务的电脑，目录为 `data/bimanual/`，仅在可信网络提供访问。

开发部署时确保 Web 进程可定位源码工作区 `MORLA_WS`。评估解释器默认为工作区的 `.venv/bin/python`，可通过 `MORLA_BIMANUAL_PYTHON` 指定。双击脚本可用 `MORLA_WEB_PYTHON` 指定 Web 解释器。下面保留命令行方式供部署与复现。

## 1. 环境

本项目已配置好本机的 `.venv` 时，直接运行下面的帮助命令。

```bash
.venv/bin/python tools/bimanual_cli.py --help
```

新电脑可从仓库根目录建立独立的 Python 3.12 环境。用 `uv` 安装时执行以下两行。

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r tools/bimanual/requirements.txt
```

也可使用 `python3.12 -m venv .venv` 和 `.venv/bin/python -m pip install -r tools/bimanual/requirements.txt`。从本仓库源码直接读取 ROS 包、配置、URDF 与 MJCF。UDP 和 TCP 模式无需 ROS 2、Web 服务或手的 SDK。仅运行 `record` 和 `pilot` 需要 Python 3.10+ 和 NumPy。评估使用独立环境，ROS 2 旁听使用与 ROS 匹配的系统 Python。

## 2. 连接 MORLA-XR

1. 电脑与 Quest 接入同一局域网。MORLA-XR 里选择「连接方式 → UDP」，「位姿主机地址」填写**电脑的局域网 IPv4**，「位姿端口」填 `9000`。已有接收器占用端口时看第 6 节。
2. 在「追踪输入」选择「标准输入」和「输出侧 → 双侧」。放下两只手柄，开启裸手追踪，关闭 IOBT。单独做手部采集时关闭「视频接收」，避免等待必需的相机首帧。使用支持 `@q3m` 和时钟握手的当前 MORLA-XR。
3. 先在电脑执行下一节的 `pilot` 命令，再在头显点「开始发送」或「关闭设置并开始 / 恢复发送」，松开点击时的捏合，双手进入视野。UDP 下以电脑两侧的帧计数为准。录制期间保持同一坐标原点，不重置视角，不切换输入模式。

## 3. 一次录完标定与四段预实验

```bash
.venv/bin/python tools/bimanual_cli.py pilot --source udp --wait-timeout 90 --output data/bimanual/pilot_01
```

**从终端显示“双手就绪”开始计时。** 每项前有 5 秒准备，终端显示动作并发出响铃请求，实际是否有声音取决于终端设置。可把电脑放在透视可见的位置。动作开始与结束时稍停，整段保留双手在视野内，避免手指长时间互相遮挡。

| 默认时间 | 文件 | 动作 | 检查重点 |
|---|---|---|---|
| 5–10 秒 | `neutral.npz` | 双手自然张开，手指伸直，腕部稳定 | 为同一受试者建立固定掌轴 |
| 15–30 秒 | `clips/A_pinch.npz` | 固定双腕，拇指与食指从张开到捏合，缓慢重复 3 次 | 手腕基本不动时，开口与捏合中心如何变化 |
| 35–50 秒 | `clips/B_move.npz` | 双手保持轻捏，同向平移时逐渐靠拢，再一起返回 | 相对位置和整体移动能否同时保留 |
| 55–70 秒 | `clips/C_left_still.npz` | 左手保持位置与手型，右手靠近、远离 | 左手输入抖动与模型漂移 |
| 75–90 秒 | `clips/D_right_still.npz` | 交换角色，右手固定，左手靠近、远离 | 核对左右路由和右手漂移 |

`--duration 15` 指每个动作的时长，标定仍为 5 秒。工具按接收端单调时钟切片，另外保留包含准备阶段的 `session.npz`。张掌片段自动生成 `axes.json`。静止片段自动带上左右标记。Ctrl+C 提前结束时会尝试保存连续记录与已完成的片段，并提示缺项。再次录制用新目录，如 `pilot_02`。已有文件和结果目录均不覆盖。

先检查输入，尤其要确认 C 段左腕运动范围小，D 段右腕运动范围小。以下命令中的 `P` 在当前终端有效。

```bash
P=data/bimanual/pilot_01
.venv/bin/python tools/bimanual_cli.py inspect --input "$P/session.npz"
.venv/bin/python tools/bimanual_cli.py inspect --input "$P/clips/C_left_still.npz"
```

- 看左右有效帧数、配对率、时差 P95、分段数、最长帧间隔及各段连续时长合计。配对率等于配对帧数除以较大一侧的原始帧数。两手同时消失时，单看配对率会漏掉断流。连续时长为各段末帧减首帧的总和，短于设定时长约一帧属正常现象。
- 预实验建议优先复查配对率低于 90%、明显短于设定时间或有多个分段的动作。保留失败原文件与原因。正式统计的质量标准应在测试前固定。
- 检查 A 段的人手拇食指间距能否反复减小，B 段的两捏合中心间距是否明显变化。可用已知间距的两处标记独立检查单位和左右方向。

## 4. 批量评估

```bash
P=data/bimanual/pilot_01
.venv/bin/python tools/bimanual_cli.py evaluate --input "$P/clips" --calibration "$P/axes.json" --pairs XX GG
```

打开 `data/bimanual/pilot_01/clips_eval/clips.csv` 总览各片段与配对。进入 `clips_eval/A_pinch/report.html` 可离线切换指标、拖动时间条、逐帧查数值。批量输入只扫描指定目录第一层的双手录制 NPZ，选 `clips` 可避开标定与整场记录。

如需同时看四种配对，用新目录运行下面的命令。若打算把 XG、GX 作为未参与调参的组合，开发时可只用合成输入测试混合回放。先固定设置，再另录一批正式输入，避免依据混合手结果反复调参。

```bash
.venv/bin/python tools/bimanual_cli.py evaluate --input "$P/clips" --calibration "$P/axes.json" --pairs all --output "$P/all_eval"
```

| 配对 | 左手 | 右手 |
|---|---|---|
| XX | XHand | XHand |
| GG | Gaia Hand 20 | Gaia Hand 20 |
| XG | XHand | Gaia Hand 20 |
| GX | Gaia Hand 20 | XHand |

仅评估单个 NPZ 时，把 `--input` 改为该文件，如 `"$P/clips/A_pinch.npz"`。默认在文件旁新建 `A_pinch_eval`。不加 `--pairs` 时默认 XX、GG。也可只算一种配对，如 `--pairs XG`。每个片段对用到的每只单手只运行一次重定向，各组合取相同帧号、同侧已算出的关节与指尖结果。

## 5. 回放与结果判读

以下为 macOS 窗口回放命令。Linux 桌面用 `.venv/bin/python` 替换 `.venv/bin/mjpython`。无显示器时使用普通 Python 并加 `--check-only`，只运行逐帧的 MJCF 与 URDF 一致性校验。

```bash
.venv/bin/mjpython tools/bimanual_cli.py replay --input "$P/clips_eval/A_pinch" --pair XX --speed 0.5
.venv/bin/mjpython tools/bimanual_cli.py replay --input "$P/all_eval/B_move" --pair XG --speed 0.5
```

橙色为人手追踪指尖，绿色为机器人模型指尖。空格暂停，J/K 后退或前进一帧，R 从头开始。加 `--once` 播完退出。轨迹按已记录的时间播放，断流处停留在上一有效帧，恢复后跳至新段。回放只做运动学更新，未进行接触或动力学仿真。

每个片段的结果包含以下文件。

| 文件 | 用途 |
|---|---|
| `report.html`、`curves.png` | 交互曲线与静态图。将 HTML 和相邻文件一起复制可保留下载链接 |
| `summary.csv` | 每种左右配对一行的误差、覆盖时长和来源 |
| `frames.csv` | 每帧的时间、原始左右行号、分段、配对时差、误差、开口和中心间距 |
| `result.npz` | 共同坐标中的人手骨架与十指尖，各手的关节名、关节目标、手根变换、五指尖、单帧计算用时 |
| `meta.json` | 输入、标定与模型文件的 SHA-256，软件版本、来源、假设及汇总 |

以拇指尖与食指尖（索引 4、8）的中点为单手捏合中心。每帧定义相对向量为右中心减左中心，整体中点为两中心平均。人手与模型均在相同的三维坐标中计算，XYZ 对应 Unity 的 X、Z、Y，单位米。表格误差用毫米，RMSE 在同一片段的有效配对帧上等权计算。

| 先看哪些列 | 如何判断 |
|---|---|
| `left_opening_error_rmse_mm`、`right_opening_error_rmse_mm` | 拇食指间距偏差。开口偏差大时先排查指尖映射，整体平移手腕无法改变开口 |
| `relative_absolute_rmse_mm` | 模型与人手的左右相对向量之差，保留起始偏差，方向也计入误差 |
| `relative_motion_rmse_mm` | 每段分别扣掉首帧相对向量后再比较变化。与上一项一起看可区分固定偏置和运动中的偏差。断流重设参考，单帧段的变化必为零 |
| `midpoint_motion_rmse_mm`、`midpoint_absolute_rmse_mm` | 两手整体移动的误差和保留初值的整体位置误差 |
| `fingertip_rmse_mm`、`pinch_center_rmse_mm` | 十个指尖和两捏合中心相对人手的空间误差，也受手型尺寸与安装假设影响 |
| `still_drift_max_mm`、`human_still_drift_max_mm` | 指定静止侧的模型和人手捏合中心距各段起点的最大距离。先排除人手本来就在动。无指定侧留空 |
| `wrist_rmse_mm` | 双腕位置偏差，只有提供对齐的外部机器人腕姿时才填 |

**结果边界。** 默认把人手腕姿作为机器人腕姿，尺度为 1。张掌标定只用腕、食指根、中指根和小指根估计固定掌轴，不拟合指尖，不估计真实法兰偏移。不提供标定时沿用 Stage 0 的默认轴与零偏移，建议只用于调试。模型由独立 DexPilot 关节目标经 FK 得到，未求解机械臂 IK、限位或双手协调优化，无法据此判定真机跟踪精度、接触、抓取或交接是否成功。四次配对复用的是一次运动，统计时保留原始片段编号。

## 6. 其他采集方式

### 自定义录一段

```bash
.venv/bin/python tools/bimanual_cli.py record --source udp --duration 20 --static-side left --label S01 --output data/bimanual/custom/S01.npz
.venv/bin/python tools/bimanual_cli.py evaluate --input data/bimanual/custom/S01.npz --calibration data/bimanual/pilot_01/axes.json --pairs all
```

`--static-side` 用于任务设计上要求某一侧静止的片段，双手都动时去掉。若需单独标定，运行第一行时去掉静止标记，设 `--duration 5`，双手自然张开，保存为 `data/bimanual/open.npz`，然后运行以下命令。单独张掌片段至少要有 10 帧有效配对。

```bash
.venv/bin/python tools/bimanual_cli.py calibrate --input data/bimanual/open.npz --output data/bimanual/open_axes.json
```

### TCP 有线或无线

USB 调试已授权的设备可选择 XR 的 TCP 有线模式，主机填 `127.0.0.1`，端口 `8000`。命令执行后在头显开始发送。下一次采集先启动接收端再恢复发送。

```bash
adb reverse tcp:8000 tcp:8000
.venv/bin/python tools/bimanual_cli.py pilot --source tcp --wait-timeout 90 --output data/bimanual/usb_01
```

无线 TCP 在命令中加 `--host 0.0.0.0`，XR 选择 TCP 无线，主机填电脑局域网地址。在可信局域网内使用，端口可通过 `--port` 修改。

### MORLA 已在接收 Quest

使用 `--source ros2` 在已有的 ROS 2 Humble 环境只读订阅 `/quest3/left_teleop_events` 与 `/quest3/right_teleop_events` 的 v3 快照。使用与接收节点相同的 `ROS_DOMAIN_ID`。确认同一接收节点的参数为 `arm_side:=both`、`publish_teleop_events:=true`、`publish_landmarks_left:=true`、`publish_landmarks_right:=true`、`convert_to_robot:=false`。不连接机器人也可以使用。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
/usr/bin/python3 tools/bimanual_cli.py pilot --source ros2 --wait-timeout 90 --output data/bimanual/ros_01
```

如果需要单独启动 ROS 接收节点且 UDP 端口空闲，在另一个已经加载 ROS 环境的终端运行以下命令。已有接收器时跳过。

```bash
ros2 run morla_input quest3_udp_mocap --ros-args -p protocol:=udp -p arm_side:=both -p publish_teleop_events:=true -p viz:=false
```

录制后用独立环境做 `inspect` 和 `evaluate`。已有 Web 或 ROS 遥操作任务的驱动状态独立于本工具，纯采集时避免让它们同时控制设备。

### 导入两份已有的 Stage 0 录制

```bash
.venv/bin/python tools/bimanual_cli.py import-stage0 --left data/stage0_quest3/left.npz --right data/stage0_quest3/right.npz --output data/bimanual/imported.npz
```

使用 [Stage 0 录制器](../tools/quest3_stage0_recorder.py) 生成的左右文件，按实际路径替换。必须是同一头显、同一次动作、同一接收主机、相同世界坐标下的并行记录。旧文件缺少接收会话与父坐标标识，程序无法证明这一点。需要 `raw_unity_landmarks`、`wrist_pose`、`recv_mono_ns` 和 `side`，优先用 `quest_sent_ns`，缺少时双侧一起退回接收端单调时钟。缺腕姿的 PoseArray 片段无法恢复世界坐标。无重叠、左右颠倒或混合实录与演示数据时无法评估。

## 7. 数据定义与复现

- 直连路径复用 [PacketGuard](../src/common/morla_input/morla_input/packet_guard.py) 的时钟握手、时效与顺序校验以及 [快照校验器](../src/common/morla_input/morla_input/quest_snapshot.py)。直连使用 Quest 单调发送时间，ROS 使用接收节点估算的源时间。腕姿与关键点必须来自同一侧的连续更新，字段时间差不超过 5 ms。UDP 还要求在同一数据报。请勿把旧的无封装裸文本流当作当前协议。
- 每侧保留通过协议解码的样本，包括配对阶段被剔除的行。字段前缀为 `left_`、`right_`，后缀为 `wrist`（xyz 米和 xyzw 四元数）、`landmarks`（腕局部 21×3 米）、`sent_ns`、`recv_ns`、`seq`、`epoch`、`valid`、`usable`。无效协议包只有计数，不保存原始网络包。
- 两侧按时间单调、一对一就近配对，`--max-skew-ms` 默认 8。配对索引、时间中点、右减左时差和分段号分别保存在 `pair_indices`、`paired_ns`、`skew_ms`、`segment`。任一侧超过 `--gap-ms`（默认 100）或穿过无效骨架会切段并重置求解器和滤波器。时钟与质量统计在 `metadata_json`。配对时间反映源消息时间，不能推断相机曝光同步精度。
- [单手映射](../tools/bimanual/models.py) 直接加载仓库的 [XHand 控制器](../src/robots/xhand/morla_xhand_hand/morla_xhand_hand/retargeting.py) 与 [Gaia 控制器](../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/retargeting.py)，共用 DexPilot 方案与各型号原配置。XHand 的 12 维目标含右食指硬件符号处理。Gaia 的 16 维主动关节目标经耦合关系产生 20 关节姿态。结果中如 `X_left_q`、`G_right_q` 为弧度，顺序见同前缀 `names`。世界系 `tips` 按拇、食、中、无名、小指排列。回放复用 MORLA 的组合编译与 [MuJoCo 场景构建](../src/common/morla_runtime/morla_runtime/composable_scene.py)。
- 标定文件的 `root_to_wrist` 将手模型根系方向映射到 Unity 腕局部，包含一次手性变换，矩阵正交且行列式为 −1。各模型 `offset_m` 为手根在 Unity 腕局部中的位置，初始为零。有独立外参时可另存新版本并填入测量值。不要用评测片段的指尖轨迹反向拟合这些参数。
- 可选参数 `--robot-wrists external.npz` 只用于单个输入。需要与录制完全相同的 `paired_ns`，`wrist` 形状为 `(N,2,7)`，左右依次排列，已经换算到与人手相同的世界系、腕参考点和方向约定。原始机械臂法兰位姿不可直接代入。一次调用中的所有配对使用这一条外部腕轨迹，各配对有独立反馈时分别执行。手指仍使用预测目标。

### 无头显自检

```bash
.venv/bin/python tools/bimanual_cli.py demo --output data/bimanual/check.npz
.venv/bin/python tools/bimanual_cli.py evaluate --input data/bimanual/check.npz --pairs all
.venv/bin/python tools/bimanual_cli.py replay --input data/bimanual/check_eval --pair GX --check-only
```

生成的合成片段及报告会标注演示来源，不用于论文结论。安装 pytest 后可执行 `.venv/bin/python -m pytest tools/bimanual -q`。录制与结果默认放在已被 Git 忽略的 `data/bimanual/`，请独立备份原始数据、标定、脚本版本与结果。

### 一直等不到双手时

- 未收到握手时，核对 UDP 的目标 IP、端口、电脑防火墙与局域网隔离，检查 XR 的位姿发送状态、视频首帧门控和设备追踪权限。
- 显示一侧时，核对输出侧、手柄睡眠状态和遮挡。遇到 `unsupported_frame`，关闭全身输入后重启采集。连接会话变化会提前结束录制。
- ROS 旁听时先用 `ros2 topic list` 确认两侧事件话题。只有 `/hand_landmarks/...` 时需启用 v3 事件发布或使用直连。
- 重新评估已存在的输入时，用 `--output` 指定新目录，保留前一版结果。导出失败时先逐个检查批量目录里的输入是否都是本工具的双手录制。
