# GaiaHand 20 接入记录

基于 MORLA `f71acc5`，2026-12-29 在 macOS arm64 进行离线验证。对应[移植计划](GAIAHAND20_INTEGRATION_PLAN.md)。[驱动说明](../../src/robots/stellarobot/morla_gaiahand_driver/README.md)包含安装、启动、只读审计及设备绑定步骤。

**当前状态（2026-12-30）：实体右手已通过单手台架标定并开放闭环控制，且已新增右手 Quest 3 仿真与真机 Web 预设（`gaiahand-right-quest-sim`、`gaiahand-right-quest-real`）；左手实体、双手同步及 Quest 3 真机头显联调尚未测试。** 未通过设备专属台架验收的实例仍强制只读，只读会话的停止、重置、急停和清理均不下发控制码，无法代替实体急停。详见[2026-12-30 右手真机与 Web 预设日志](GAIAHAND20_REAL_HAND_AND_WEB_2026-12-30.md)。

## 设备与数据契约

- 厂商为星际光年，型号 GaiaHand 20，SDK 型号键 gaia20。驱动包 morla_gaiahand_driver，模型包 gaiahand_description。执行器为 `morla.stellarobot.gaiahand20@1.0.0`，控制器为 `morla.stellarobot.gaiahand20.retarget@1.0.0`。
- left_hand 和 right_hand 独立实例，每只手使用独占的 `serial:<by-id 文件名>`。右手使用 CANable 2.5 SLCAN，电机固件 v1.4.5。实体手 SN 待登记。[部署示例](../../src/robots/stellarobot/morla_gaiahand_driver/config/deployment.dual.real.example.yaml)与 Quest 装配配套，保留占位符和未验收标记。
- 主动关节按 thumb、index、middle、ring、little 顺序排列，分组维数为 4、3、3、3、3。控制与反馈均使用 rad，速度使用 rad/s。四个从动远节按对应第三关节的角度联动。左右手分别采用对应模型限位。SDK 顺序、正号和零偏均待实测，尤其是食指和无名指侧摆。
- 底座 +Z 指向四指，+X 指向屈曲方向。左手食指靠 −Y，右手靠 +Y。Quest 绑定使用 unity_left_handed_v1，首次加载时可能丢弃超过时限的帧。手腕安装变换必须另行标定。
- 反馈用主机单调时钟读取起始时刻，默认最长 500 ms。丢失位置或速度、非有限数、状态表不完整、单电机离线会撤销当前帧有效性，后台继续轮询。电机状态独立计时，最多 4 Hz。仅有布尔在线状态时不写电机遥测。SDK 是否返回旧缓存、线程安全和原生调用超时上界尚未验证。当前没有自动重连或重放。
- 支持串口和带主板 SLCAN 的参数传递。SDK 单独安装，目标为 Ubuntu 22.04 x86_64、Humble、Python 3.10、handsdk 1.1.1。详见 [SDK 摘要](../../src/robots/stellarobot/morla_gaiahand_driver/PROVENANCE.json)。未打包厂商 wheel 或共享库。对外分发前需确认模型及 SDK 授权。

## 验收工作单

| 阶段 | 状态 | 范围和证据 |
|---|---|---|
| M0 | PASS | 四条模型记录，目录诊断为空。五份装配与右手真机部署样例 CLI 编译通过。Web API 能列出组件并加载四个预设（含 `gaiahand-right-quest-sim` 与 `gaiahand-right-quest-real`），且 `test_web_right_quest_sim_runtime` 在 robot 主机跑通 Quest 输入到 MuJoCo 右手仿真闭环。见 [驱动测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_driver.py) 和 [场景与数据测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_scene_and_data.py)。 |
| M1 离线 | PASS | SDK 替身覆盖左右帧键、状态表重排、非有限数、离线、过期、缺帧、禁运动和关闭不回零。冲突资源编译拒绝，缺少 hand 时预检报告缺失。 |
| M1 实体 | PARTIAL (RIGHT PASS) | 右手全 16 电机使能状态反馈（`0 -> 7`，~1.10 s）、方向与速度极性、急停阻断（`7 -> 0`）、使能防残留突跳及断连保持行为（`supports_watchdog=False`）已在 robot 主机实测；左手实机、物理拔线与 `hand_zero()` 未测。 |
| M2 软件 | PASS | Ubuntu 22.04 Humble（`192.168.50.5`）完成 `colcon build --symlink-install --packages-up-to gaiahand_description morla_gaiahand_driver`（7 包）并发现 4 个模型（0 诊断）。Fake 双手 DDS 闭环通过。Mac 与 Ubuntu 均通过全部 17 项驱动测试，Ubuntu 另含 `torch` + `dex_retargeting` 全部重定向及 Web 仿真闭环测试通过。 |
| M2 实体 | PARTIAL (RIGHT PASS) | 实体右手已在 `~/.config/morla/gaiahand20/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00.json` 落盘校准并跑通 `GaiaHandAdapter` 与 `RuntimeSession` 使能-微动-软暂停-急停-重使能-停止全流程；左手与双手实机未测。 |
| M3 离线 | PASS | [重定向测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_gaiahand_retargeting.py)使用 dex-retargeting 0.5.0 与 Torch，覆盖左、右合成张手、握拳、外展、对捏、异常骨架、独立 hold 和 epoch 重置。真实佩戴和指尖视觉对齐未测。 |
| M4 离线 | PASS | 91 帧 Fake 数据经 HDF5、align、validate、LeRobot 导出、PyArrow 回读。state 和 action 各 32 维，温度、电压、在线和 FSM 独立保存。未验证现场断流落盘、实体回放或外部训练程序。 |
| M5 | PASS | [模型测试](../../src/robots/stellarobot/gaiahand_description/test/test_gaiahand_description.py)每侧 8 组姿态比较全部连杆 FK。两手同场 40 关节、32 执行器、8 条约束。运动学回放、Nero 法兰挂载和 500 步物理跟随通过。碰撞关闭，未校准力学和伺服参数。 |
| M6 | NOT_RUN | 未做真实 Quest、实体单手和双手、整机联调、急停后恢复、8 小时长稳。 |

## 2026-12-30 右手台架记录

- Ubuntu 22.04 x86_64（`loopkok@192.168.50.5`），ROS 2 Humble，HandSDK 1.1.1，右手 `v1.4.5` via CANable 2.5 SLCAN（`/dev/serial/by-id/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00`，TTY 115200，仲裁 1 Mbps / 数据 2 Mbps）。只读审计通过，4 轮各 100 帧平均 40.89–41.14 Hz（修改后另复测 5 帧只读审计通过）；16 电机全部在线、`error_code=0`，主关节 SDK 限位与 URDF 一致，静息零位抖动 ≤ 0.0045 rad。
- **异步使能状态机发现与修复**：早期测试仅等待 0–300 ms 即查询 `fsm_state` 而读到 `0`；实测持续轮询显示 `enable_all_motors_broadcast(True)` 后全 16 电机需 **1089.6–1109.6 ms**（5 轮连续往返 + 恢复试验均稳定收敛）才进入 **`fsm_state = 7`**，`emergency_stop()` 或 `enable_all_motors_broadcast(False)` 后在 `< 20 ms`（含 16 电机轮询共 82.5–112 ms）回落至 **`fsm_state = 0`**，且能立刻阻断运动。
- **使能残留目标突跳与修复**：实测若在 `index_joint_2` 从 `0` 向 `0.30 rad` 运动途中于 `0.145 rad` 急停，直接再次 `enable_all_motors_broadcast(True)` 会立刻继续冲向 `0.2941 rad`（不论中途是否调用 `enable_all_motors_broadcast(False)`）。驱动现于 `activate()` 在电机仍处于 `fsm_state = 0` 时先向硬件写入限幅后的当前实测关节角覆盖旧目标，再下发使能，实测重使能最大位移仅 `0.00014–0.00164 rad`。
- **16 关节方向与断连行为**：全 16 关节逐一微动（±0.06 至 +0.20 rad）均按 `signs = [+1]*16` 同向响应且速度符号一致（拇指关节 `thumb_joint_3` 在直立零位姿态下运动至约 `0.128 rad` 时触及自身行程/机构阻尼而不再继续增大，无故障告警；对应内部 `motor 2` 正向转动 `+7.46°`）。在保持 `middle_joint_2 = 0.1518 rad` 时直接 `close()` 串口断开主机通信 1 s 后重连，读回 `0.1514 rad`、`fsm_state = 7`——固件保持当前位姿而非看门狗卸力，符合 `supports_watchdog = False`。
- **单帧广播提示**：在部分状态刚切换后的单次 `use_broadcast=True` 下发中偶发未执行（`Stage L` 与 `LIVE_ZEROED` 阶段曾出现一次），而持续周期流式下发（`submit()` / `release()` 保持）可稳定到位。
- **实机全生命周期通过**：写入校准文件 `~/.config/morla/gaiahand20/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00.json`（`disabled_fsm=0`、`enabled_fsm=7`、`enable_state_feedback=true`、`feedback_tolerance_rad=0.02`、`home_verified=false`），通过 `GaiaHandAdapter` 完成 `prepare -> activate (1313.6 ms) -> submit (+0.08 rad -> 0.0734 rad) -> release (拒收 disarmed submit) -> 中途急停后重使能保持 (jump=0.00014 rad) -> 回零 (0.0046 rad) -> stop`，并跑通 `RuntimeSession` (`activate -> acquire -> submit +0.05 -> 0.0055 -> stop`, `status='STOPPED'`, `errors=[]`)。
- **Quest 3 右手 Web 仿真与真机预设**：
  - `gaiahand-right-quest-sim`（[assembly.right.quest.sim.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.right.quest.sim.yaml)）：默认 `quest.backend: fake`（离线/无头显可直接启动仿真，连接真机 Quest 3 时在 Web 切换为 `real`）、`right_hand.backend: sim`、`scene_camera`（`morla.camera` `sim`）与 `morla.stellarobot.gaiahand20.retarget` 绑定；在 `192.168.50.5` 通过 `TestClient` 经 `/api/v2/sessions` 完成 `prepare -> activate -> ingest_frame -> stop` 闭环仿真测试。
  - `gaiahand-right-quest-real`（[assembly.right.quest.real.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.right.quest.real.yaml)）及配套台架部署模板 [deployment.right.quest.real.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/deployment.right.quest.real.yaml)：默认 `quest`（`backend: real, protocol: tcp_wired, tcp_port: 8000`）与 `right_hand`（`backend: real, connection_mode: slcan, move_speed: 0.5`）；Web 模板不预填 `device_id`，启动前需在 Web 为 `right_hand` 与 `quest` 填写/选择设备标识（编译器按 `serial_by_id_parameter: "port"` 自动规范为 `serial:<basename>`）。
- 当前未连接左手，ADB 未发现 Quest 3；左手实机、双手联调与 M6（Quest 真机、整机联动、物理拔线与长稳）仍待后续实测。详情见[2026-12-30 真机与 Web 预设日志](GAIAHAND20_REAL_HAND_AND_WEB_2026-12-30.md)。

## 模型复现

原厂两份 URDF 摘要与计划一致。保留 42 个原始 STL，仅修复右手原始全零惯量张量。右手小指第一节的 CSV 给出全零，而 URDF 有效，保留 URDF 值。补齐零限值，按 STL 局部 +X 包围盒端面估算指尖。两侧 CAD 质量和尺寸差异保留。详见[来源与摘要](../../src/robots/stellarobot/gaiahand_description/PROVENANCE.json)。

从仓库根目录运行，生成依赖 NumPy、SciPy、MuJoCo。更新原始模型后需同时核对描述文件中的关节名、顺序和限位。

```bash
models=src/robots/stellarobot/gaiahand_description
python3 "$models/scripts/patch_gaiahand_urdf.py" ../星际光年/03.URDF
python3 "$models/scripts/make_gaiahand_mjcf.py"
```

## 复测

在已加载 MORLA 包的 Python 环境运行。数据测试需要 h5py、PyArrow 和 OpenCV，Web 测试需要 FastAPI TestClient。检查 pytest 的跳过项，尤其是实际求解器。

```bash
python3 -m pytest -q src/robots/stellarobot src/common/morla_runtime/test/test_passive_joint_scene.py
python3 -m pytest -q src/common/morla_runtime/test/test_sim_modes.py src/common/morla_runtime/test/test_sim_mujoco.py
bash scripts/test_composable.sh --layer pure
bash scripts/test_composable.sh --layer web
```

本轮补充的 `gaiahand-right-quest-sim` 与 `gaiahand-right-quest-real` Web 预设已纳入 [场景与数据测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_scene_and_data.py)（含 `--layer web` 预设/编译校验及带 Torch 环境的 Web 会话闭环测试），并在本机与 `192.168.50.5` 双端核对通过。
