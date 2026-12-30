# 星际光年 GaiaHand 20 右手真机闭环与 Quest 3 Web 预设实施与验收日志（2026-12-30）

记录时间：2026-12-30。基线提交：`eb81b76`。对应计划与总览：[移植计划](GAIAHAND20_INTEGRATION_PLAN.md)、[2026-12-29 接入与离线验收日志](GAIAHAND20_IMPLEMENTATION_2026-12-29.md)、[接入记录与工作单](gaiahand20.md)、[驱动使用说明](../../src/robots/stellarobot/morla_gaiahand_driver/README.md)。

> **验收边界声明**：本轮在 `loopkok@192.168.50.5`（Ubuntu 22.04 x86_64、ROS 2 Humble、Python 3.10.12、HandSDK 1.1.1）连接实体右手（电机固件 `v1.4.5`，CANable 2.5 SLCAN `/dev/serial/by-id/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00`）完成了只读审计、异步使能状态机核验、使能防残留突跳、急停/断连核验与 `GaiaHandAdapter` / `RuntimeSession` 单手真机闭环控制；并在本机（macOS arm64，Python 3.13.5）与 robot 主机完成了右手 Quest 3 仿真与真机两套 Web 预设的注册、CLI 编译、Web API 装载及 MuJoCo 重定向仿真闭环测试。**实体左手、双手实机同步与真机头显（Quest 3 在环）整机遥操尚未实测。**

---

## 一、右手真机台架实测与驱动门禁闭合

### 1. 台架关键发现

- **只读与总线稳定性**：右手经 CANable 2.5 SLCAN（TTY `115200`、CAN 仲裁 `1 Mbps` / 数据 `2 Mbps`）执行 4 轮各 100 帧及改后 5 帧 `gaiahand_audit`，全 `16/16` 电机在线且 `error_code = 0`，平均读取速率 `40.89–41.14 Hz`，SDK 原始关节限位与 URDF 一致，零位静息传感器抖动 `<= 0.0045 rad`。
- **异步使能状态机（`0 -> 7`）**：实测 `enable_all_motors_broadcast(True)` 返回排队命令串后并非立即可读使能完成；5 轮以上连续往返轮询表明全部 16 个电机稳定收敛至 `fsm_state = 7` 耗时 **`1089.6–1109.6 ms`**，而 `emergency_stop()` 与 `enable_all_motors_broadcast(False)` 可在 **`< 20 ms`** 内回落到 `fsm_state = 0`（含全 16 电机逐号校验共 `82.5–112 ms`）并立即阻断后续运动。
- **中途急停后的残留目标突跳**：实测若 `index_joint_2` 从 `0` 向 `0.30 rad` 运动至 `0.1452 rad` 时急停，直接再次调用 `enable_all_motors_broadcast(True)`（即使中间调用过失能广播）仍会继续冲向 `0.2941 rad`。为此在失能态写入限幅当前实测关节角后再下发使能，重使能实测位移降为 `0.00014–0.00164 rad`。
- **极性、物理限位与看门狗**：全 16 关节逐一正向微动均按 `signs = [+1]*16` 同向响应，速度符号一致（其中直立零位下 `thumb_joint_3` 在约 `0.128 rad` 触及机械行程极限，无故障告警）；保持 `middle_joint_2 = 0.1518 rad` 直接断开串口 `close()` 1 s 后重连测得 `0.1514 rad`、`fsm_state = 7`，证实固件断连后保持当前位姿、无看门狗自动卸力（`supports_watchdog = False`）。

### 2. 代码与主机标定变更

- **[calibration.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/calibration.py)**：新增 `MotionCalibration` 与 `load_calibration()`，从 `~/.config/morla/gaiahand20/<by-id文件名>.json` 加载单手实测标定；支持可选 `enable_state_feedback`（默认 `true`，仅当显式为 `false` 时允许 `enabled_fsm == disabled_fsm`）与 `feedback_tolerance_rad`（默认 `0.02`，合法范围 `[0, 0.1]`）。
- **[adapter.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/adapter.py)**：
  - 将使能等待窗口设为 `enable_settle_timeout_s = 2.5`、停机校验设为 `stop_settle_timeout_s = 0.5`、`stop_wait_s = 1.5`。
  - `activate()` 在下发 `enable()` 前先在 `fsm_state = 0` 下向硬件写入限幅当前实测关节角覆盖板端残留目标；`_poll()` 在每次 4 Hz 状态更新周期复核 `verify_motors()` 并重读新鲜编码器帧；限位校验按 `feedback_tolerance_rad` 容忍静息零位微抖，但发送保持位与动作目标仍严格限幅在 URDF 关节区间内。
  - `FakeGaiaHand` 与 `GaiaHandAdapter` 统一输出 `software_dispatch_authorized`、`motor_enabled_verified`、`physical_stop_verified` 状态标志。
- **[transport.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/transport.py)**：兼容 `enable_all_motors_broadcast(True)` 返回 `enable_all_motors_broadcast_<id>` 排队标识符，并保留 `verify_motors()` 逐电机核验 `online`、`error_code == 0`、`soft_version` 与目标 `fsm_state`。
- **[test_driver.py](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_driver.py)**：新增异步使能收敛、使能超时报错、重使能残留目标防突跳及 `enable_state_feedback=false` 降级标志测试（共 17 项）。
- **robot 主机本地标定与实机全流程**：已在 `192.168.50.5` 写入 `~/.config/morla/gaiahand20/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00.json`（`disabled_fsm=0`、`enabled_fsm=7`、`enable_state_feedback=true`、`feedback_tolerance_rad=0.02`、`home_verified=false`），完整跑通 `GaiaHandAdapter`（`prepare -> activate 1313.6 ms -> submit +0.08 rad -> release -> 中途急停防跳 0.00014 rad -> 回零 -> stop`）与 `RuntimeSession`（`activate -> acquire -> submit +0.05 rad -> stop`，`status='STOPPED'`、`errors=[]`）。

---

## 二、Quest 3 右手仿真与真机 Web 预设

依据 [descriptors.json](../../src/robots/stellarobot/morla_gaiahand_driver/config/descriptors.json) 与 [compiler.py](../../src/common/morla_core/morla_core/composition/compiler.py) 约束，模板的 `assembly` 不包含仅属于 `deployment` 的 `device_id` 字段（Web 端加载模板时会清空旧 `deployment`，由操作员按当次连接选择 `device_id`；`compiler.py` 根据 `serial_by_id_parameter: "port"` 自动将 by-id 文件名规范化为 `serial:<basename>`）。本次在 `morla.stellarobot.gaiahand20` 下新增两套右手 Quest 预设：

| 预设 ID | 装配与部署文件 | 核心配置说明 |
|---|---|---|
| `gaiahand-right-quest-sim` | [assembly.right.quest.sim.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.right.quest.sim.yaml) | 对齐 `fr3-sim`/`cr5-sim` 惯例：`quest`（`backend: fake, side: right`）保证无头显/离线也可在 Web 直接启动仿真（佩戴 Quest 3 时可在 Web 下拉切换 `backend: real`）；`right_hand`（`backend: sim, side: right`）；`scene_camera`（`morla.camera` `backend: sim`, `640x480@30`）；绑定 `morla.stellarobot.gaiahand20.retarget`（`deadman: quest.right_hold`, `max_age_ms: 250`, `input_basis_id: unity_left_handed_v1`）；`metadata.simulation: {mode: kinematic, display: web}`。 |
| `gaiahand-right-quest-real` | [assembly.right.quest.real.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.right.quest.real.yaml)<br>[deployment.right.quest.real.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/deployment.right.quest.real.yaml) | 预置真机默认参数：`quest`（`backend: real, side: right, protocol: tcp_wired, tcp_port: 8000`，无线时切为 `udp`）；`right_hand`（`backend: real, side: right, connection_mode: slcan, port: /dev/serial/by-id/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00, has_main_board: true, slcan_tty_baudrate: 115200, slcan_arbitration_bitrate: 1000000, slcan_data_bitrate: 2000000, smooth_level: 3, move_speed: 0.5, rate_hz: 50, max_joint_step_rad: 0.15, max_sample_age_ms: 500`）；`capture.sensors` 采集 `right_hand.motor_telemetry`；配套 `deployment.right.quest.real.yaml` 供 CLI 编译与台架导入。 |

- [test_scene_and_data.py](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_scene_and_data.py) 新增两套预设的 Web API 加载/编译/场景渲染检查（`test_web_presets`）以及 `InputStream('quest')` 注入合成右手 21 点、经 `morla_web_manager` 会话 `prepare -> activate -> ingest_frame -> stop` 驱动右手 MuJoCo 仿真的端到端闭环测试（`test_web_right_quest_sim_runtime`）。
- **Web `控制链` 渲染缺陷修复与构建同步**：首轮在 robot 主机 Web 操作时，因 3 份 GaiaHand Quest 装配的 `bindings[*]` 未声明 `parameters` 且前端 `normalise()` / [TeleopChains.tsx](../../src/common/morla_web_manager/web/src/components/workstation/TeleopChains.tsx) 未对缺失 `binding.parameters` 做 `{}` 兜底，打开 `控制链` 面板触发 `can't access property "input_basis", q is undefined`。已在 [assembly.dual.quest.fake.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.dual.quest.fake.yaml)、[assembly.right.quest.sim.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.right.quest.sim.yaml) 与 [assembly.right.quest.real.yaml](../../src/robots/stellarobot/morla_gaiahand_driver/config/assembly.right.quest.real.yaml) 显式补齐 `parameters: {}`，同时在 [workcell.ts](../../src/common/morla_web_manager/web/src/lib/workcell.ts)、[TeleopChains.tsx](../../src/common/morla_web_manager/web/src/components/workstation/TeleopChains.tsx) 与 [workstationPresentation.ts](../../src/common/morla_web_manager/web/src/lib/workstationPresentation.ts) 完成通用 `parameters` 归一化与空值防护并重编同步 `web/dist/`（`index-khXdHAvU.js`）。

---

## 三、本机与 robot 主机核对验证结果

| 主机 / 环境 | 检查项 | 结果 |
|---|---|---|
| macOS arm64（Python 3.13.5，无 `torch`） | `bash scripts/test_composable.sh --layer {pure,fake,sim,web,external,learning}` | `pure`: **443 passed, 9 skipped**；`fake`: **41 passed**；`sim`: **31 passed**；`web`: **22 passed**；`external`: **1 passed**；`learning`: **9 passed** |
| macOS arm64 | `pytest -rs src/robots/stellarobot` | **28 passed, 4 skipped**（缺 `torch` 跳过重定向与仿真闭环 4 项，见 robot 主机补全） |
| macOS arm64 | `morla_runtime.cli --models --model-plugin morla.stellarobot.gaiahand20` + 两套右手 Quest 装配/部署 CLI 编译 | 4 条模型记录、`diagnostics: []`；`assembly.right.quest.sim.yaml` 与 `assembly.right.quest.real.yaml` + `deployment.right.quest.real.yaml` 编译通过 |
| robot 主机（`192.168.50.5`，Ubuntu 22.04，Humble，Python 3.10.12 + `torch` + `dex_retargeting`） | `colcon build --symlink-install --packages-up-to gaiahand_description morla_gaiahand_driver` | **7 packages finished**（`9.60s`） |
| robot 主机 | `morla_runtime.cli --models --model-plugin morla.stellarobot.gaiahand20` + 双装配 CLI 编译 | 4 条模型记录、`diagnostics: []`；双右手 Quest 装配/部署 CLI 编译通过 |
| robot 主机 | `pytest -rs src/robots/stellarobot src/common/morla_runtime/test/test_passive_joint_scene.py src/common/morla_web_manager/test/test_plugin_discovery.py src/common/morla_web_manager/test/test_composable_api.py` | **54 passed, 0 skipped**（全覆盖重定向、Web 预设与 Web Quest→MuJoCo 右手仿真闭环） |
| robot 主机 | `npm run test:workcell` + `npm run build` + `scripts/test_composable.sh --layer web` + 无头 Chrome CDP E2E | 前端单测 **50/50**、`--layer web` **22 passed**；`index-khXdHAvU.js` 在无头 Chrome 加载历史未带 `parameters` 配置、`gaiahand-right-quest-sim` 与 `gaiahand-right-quest-real` 并遍历全标签页 `pageErrors=[]`、`consoleErrors=[]` |
| 双端文件一致 | 全部改动与新增源码/配置/文档/前端产物 SHA-256 比对 | **完全一致（0 差异）**，robot 主机本地标定文件 `~/.config/morla/gaiahand20/usb-ElmueSoft__netcult.ch_elmue__CANable_2.5_Slcan_2053337C51435015-if00.json` 保留 |
