# 星际光年 GaiaHand 20（左右手）MORLA 接入实施与验收日志（2026-12-29）

记录时间：2026-12-29。基线提交：`f71acc5`。对应设计与交付文档：[移植计划](GAIAHAND20_INTEGRATION_PLAN.md)、[接入记录与工作单](gaiahand20.md)、[驱动使用说明](../../src/robots/stellarobot/morla_gaiahand_driver/README.md)。

> **验收边界声明**：本轮在 macOS arm64（Python 3.13.5）上完成了离线架构审查、协议缺陷复核修复、静态资产/模型目录校验、Fake/MuJoCo 仿真、数采（HDF5 → align → validate → LeRobot Parquet）与 Web API 回归。**当前环境无 Linux `handsdk` wheel、无 ROS 2 Humble / `colcon`、无 `node`/`npm`、无实体手硬件，因此 M1 实体、M2 ROS 安装闭环与 M6 整机/长稳均为未验收状态；实体后端强制只读，拒绝一切使能、运动、回零与控制码下发。**

---

## 一、交付范围总览

### 1. 独立设备与描述包（`src/robots/stellarobot/`）

- **[gaiahand_description](../../src/robots/stellarobot/gaiahand_description/package.xml)**（ROS 2 `ament_cmake`）：
  - 迁入原厂 42 个左右手 STL 网格，[PROVENANCE.json](../../src/robots/stellarobot/gaiahand_description/PROVENANCE.json) 记录全部输入文件 SHA-256 与来源/授权说明。
  - 提供可复现脚本 [patch_gaiahand_urdf.py](../../src/robots/stellarobot/gaiahand_description/scripts/patch_gaiahand_urdf.py) 与 [make_gaiahand_mjcf.py](../../src/robots/stellarobot/gaiahand_description/scripts/make_gaiahand_mjcf.py)：从原厂 CSV 回填右手 9 个零惯量连杆、补齐零 `effort`/`velocity` 限值、基于 STL `+X` 端面追加 5 个 `*_tip_link`、重写 `package://gaiahand_description/...` 路径并生成带 4 个被动 DIP `equality/joint` 约束的左右手 MJCF。
  - [models.json](../../src/robots/stellarobot/gaiahand_description/models.json) 通过 `morla_models` 索引注册 `gaiahand20_{left,right}` 的 URDF/MJCF（共 4 条记录，全仓模型总数 `33 → 37`）。
- **[morla_gaiahand_driver](../../src/robots/stellarobot/morla_gaiahand_driver/package.xml)**（ROS 2 `ament_python`）：
  - [config/descriptors.json](../../src/robots/stellarobot/morla_gaiahand_driver/config/descriptors.json)：声明 `morla.stellarobot.gaiahand20@1.0.0`（16 主动关节、`joint_variants` 左右限位、`port_roles`、`motor_telemetry` `sample_fields`、`serial_by_id_parameter: "port"`、`stop_policy: "read_only_no_control"`、`python_modules: ["hand", "serial"]` 与 Web 预设）以及 `morla.stellarobot.gaiahand20.retarget@1.0.0`。
  - [transport.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/transport.py) / [adapter.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/adapter.py) / [audit.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/audit.py)：延迟导入 `hand`（不打包二进制 wheel，详见 [PROVENANCE.json](../../src/robots/stellarobot/morla_gaiahand_driver/PROVENANCE.json)）；左右手严格双独立实例、禁止 `/dev/ttyUSB*` 与自动扫口；实体后端只读门禁拒绝 `activate`/`submit`/`operate` 且 `stop`/`release`/`close` 不发送控制码。
  - [retargeting.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/retargeting.py) 与 [gaiahand20_{left,right}_dexpilot.yml](../../src/robots/stellarobot/morla_gaiahand_driver/config/gaiahand20_left_dexpilot.yml)：支持 Unity 左手系 21 点腕局部关键点到 Gaia20 掌面坐标系（`+X` 屈曲、`+Z` 指尖、左 `-Y`/右 `+Y` 拇食指侧）的旋转不变映射与 DexPilot 求解。
  - [node.py](../../src/robots/stellarobot/morla_gaiahand_driver/morla_gaiahand_driver/node.py) 与 [gaiahand_driver.launch.py](../../src/robots/stellarobot/morla_gaiahand_driver/launch/gaiahand_driver.launch.py)：复用公共 `morla_runtime.ros_bridge` 网关。
  - 装配与部署样例：`assembly.dual.fake.yaml`、`assembly.dual.sim.yaml`、`assembly.dual.quest.fake.yaml` 与 `deployment.dual.real.example.yaml`。

### 2. 公共层通用扩展（零品牌代码）

经 `git grep` 确认 `src/common/` 与 `examples/` 中不含任何 `gaia` / `stellarobot` 品牌分支；以下 5 处改动均为通用能力：

| 文件 | 通用能力说明 |
|---|---|
| [compiler.py](../../src/common/morla_core/morla_core/composition/compiler.py) | 校验并透传 `backend_variants[backend].python_modules`；支持通用 `resources.serial_by_id_parameter`，在 `real` 后端把 Web 默认 `device_id`（by-id 文件名）规范化为 `serial:<basename>` 并参与编译期资源锁冲突检查。 |
| [session.py](../../src/common/morla_runtime/morla_runtime/session.py) | `preflight()` 通过 `importlib.util.find_spec` 检查实例声明的 `python_modules` 并并入 `missing`。 |
| [adapters.py](../../src/common/morla_runtime/morla_runtime/adapters.py) | `FakeAdapter.read()` 对声明了 `sample_fields` 的端口自动生成对应 shape/dtype 的零值合成字段。 |
| [composable_scene.py](../../src/common/morla_runtime/morla_runtime/composable_scene.py) | 允许未驱动且受有效 `<equality><joint>` 约束的被动从动关节不出现在主动控制契约中，同时拒绝链式联动、自环、已驱动或未激活约束（配套 [test_passive_joint_scene.py](../../src/common/morla_runtime/test/test_passive_joint_scene.py)）。 |
| [sim_mujoco.py](../../src/common/morla_runtime/morla_runtime/sim_mujoco.py) | 在 `configure()` 与 `kinematic` 模式下按 `eq_data[:5]` 多项式同步被动从动关节 `qpos`。 |

### 3. 回归脚本与 CI 接入

- [scripts/test_composable.sh](../../scripts/test_composable.sh)：将 GaiaHand 驱动/重定向测试接入 `pure`，数据采集与 Web 预设接入 `fake` / `web`，描述包 FK 与双手联动/挂载仿真接入 `sim`。
- [.github/workflows/composable.yml](../../.github/workflows/composable.yml)：在 `description-install` 任务（ROS 2 Humble `regular` 与 `symlink` 双安装布局）中加入 `gaiahand_description` 与 `morla_gaiahand_driver`，校验 `descriptors.json`、`models.json`、`gaiahand_audit --help` 与 4 条模型发现。

---

## 二、验收审查与二轮闭环记录

首轮审查对照厂商 `星际光年/02.HandSDK/example/gaiahand_example.py` 与 MORLA 公共 Runtime 源码，定位并实测复现了 1 项 P0 与 5 项 P1 问题；二轮复核确认已全部闭环：

| 级别 | 发现的问题 | 二轮修复与验证结果 |
|---|---|---|
| **P0** | `transport.py` 将 `get_joints_pos_vel()` 误解析为 16 维扁平列表，而厂商 SDK 实际返回按手指 ID `1..5` 分组的嵌套字典 `{pos: {1:[4],2:[3],3:[3],4:[3],5:[3]}}`，导致实机与 `gaiahand_audit` 首帧抛 `ValueError` | **已关闭**：新增 `_joint_vector()` 严格按手指 ID `1..5` 与宽度 `(4,3,3,3,3)` 解包并拦截 `None`/非有限值；[test_driver.py](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_driver.py) 全面切换为乱序嵌套协议帧并补齐 `test_audit_nested_frame`。 |
| **P1** | 50 Hz 每帧同步轮询 `get_motor_status(motor_id=None, sync=True)`、未兼容 `{id: bool}` 返回形态导致 `TypeError`，且 `_run()` 单次异常直接退出线程 | **已关闭**：`_motor_fields()` 同时兼容 `{id: dict}` 与 `{id: bool}`（仅 bool 时省略 `motor_telemetry` 避免破坏 `named_fields_v1`）；状态轮询独立限频 ≤ 4 Hz、单独记 `status_ns` 与 500 ms 保鲜校验、可配 `motor_status_timeout_s`；`_run()` 与 `audit.py` 容忍瞬时超时并可自动恢复。 |
| **P1** | 只读 `GaiaHandAdapter` 未覆写 `stop()`，`RuntimeSession.stop()` 正常清理仍调用 `emergency_stop()`，未使能时还可能触发 `Emergency stop unconfirmed` | **已关闭**：`GaiaHandAdapter.stop()` 在只读阶段直接返回 `True`、移除 `transport.stop()`、`stop_policy` 设为 `read_only_no_control`；`test_web_defaults_runtime_cleanup_and_recovery` 实测 `RuntimeSession.stop()` 0 报错且零控制码调用。 |
| **P1** | Web 端仅填 `device_id` + `port` 留空 `resource_key` 时缺少 `serial:` 前缀被 `validate_configuration()` 拒绝，且注入 `factory` 时跳过了校验 | **已关闭**：`compiler.py` 通过通用 `serial_by_id_parameter` 编译期统一归并为 `serial:<basename>` 并查冲突；`adapter.py` 移除 `factory` 旁路并由 `test_injected_factory_cannot_bypass_resource_validation` 覆盖。 |
| **P1** | `retargeting.py` 的 `reset()` 硬调 `engine.reset()` / `engine.filter.reset()`，缺少旧版 `dex_retargeting` 兼容保护 | **已关闭**：检查方法可调用性并在缺失时通过 `_build()` 重建求解器，由 `test_legacy_reset_rebuilds_solver` 覆盖。 |
| **P1** | 未接入 `test_composable.sh` / CI，且存在 `.pytest_cache` 残留与潜在 `test_retargeting.py` 模块重名冲突 | **已关闭**：重命名为 `test_gaiahand_retargeting.py`、接入 `test_composable.sh` 与 `composable.yml`、清理 `.pytest_cache`。 |

---

## 三、二轮实测验证记录

运行环境：macOS arm64，`/opt/anaconda3/bin/python3`（Python 3.13.5，pytest 8.3.4，MuJoCo 3.3.7，SciPy，h5py，PyArrow，FastAPI TestClient；无 `torch`/`hypothesis`/`node`/`npm`/ROS 2 Humble）。

| 验证项 | 命令摘要 | 结果 |
|---|---|---|
| 模型目录发现 | `python3 -m morla_runtime.cli --models` | **37 models, `diagnostics: []`**（含 `gaiahand20_{left,right}` URDF/MJCF 4 条） |
| 资产与约束一致性 | 42 STL SHA-256、URDF 正定惯量/三角不等式、4×2 mimic↔equality、16 维限位对齐、`jsonschema` 校验 | **全通过（0 偏差）** |
| 插件符合性 | `python3 -m morla_core.plugins.conformance assembly.dual.fake.yaml --instance {left,right}_hand --exercise-fake` | **左右手均 `valid: true, hardware_touched: false`** |
| 三装配 CLI 编译 | `python3 -m morla_core.composition.cli compile assembly.dual.{fake,sim,quest.fake}.yaml` | **3/3 通过** |
| 审计 CLI 入口 | `python3 -m morla_gaiahand_driver.audit --help` | **通过（exit 0）** |
| `external` 层 | `bash scripts/test_composable.sh --layer external` | **1 passed** |
| `fake` 层（含 GaiaHand 采集/Web） | `bash scripts/test_composable.sh --layer fake` | **41 passed** |
| `sim` 层（含 GaiaHand 描述/联动/挂载） | `bash scripts/test_composable.sh --layer sim` | **31 passed** |
| `learning` 层 | `bash scripts/test_composable.sh --layer learning` | **9 passed** |
| GaiaHand + 核心/运行时/遥操联合回归 | `pytest -rs test_driver.py test_gaiahand_retargeting.py morla_core/test/contracts morla_runtime/test morla_teleop/test` | **228 passed, 7 skipped**（缺 `hypothesis` 1、`torch` 6；0 失败、0 模块冲突） |
| 文档与空白卫生 | `git diff --check` + 相对 Markdown 链接扫描 | **通过（0 坏链）** |

> 注：Codex 另在临时 Python 3.12 + Torch + `dex-retargeting 0.5.0` 环境验证了 `test_gaiahand_retargeting.py` 全部 7 项（含本机跳过的 3 项 Torch 用例），见 [gaiahand20.md](gaiahand20.md)。

## 四、后续真机阶段前置门槛

进入实体联调（Ubuntu 22.04 x86_64 + ROS 2 Humble + Python 3.10 + `handsdk 1.1.1`）前，必须按 [移植计划](GAIAHAND20_INTEGRATION_PLAN.md) 依次完成：

1. **M1 实体只读审计**：核对 `PROVENANCE.json` SHA-256 安装 `handsdk`，使用 `/dev/serial/by-id/...` 运行 `gaiahand_audit` 核实真实波特率/SLCAN、采样率、电机在线表、限位差值（重点确认 `index_joint_1` / `ring_joint_1` 左右侧摆符号）、拔线新鲜度、阻塞上界与双实例线程安全。
2. **M2 ROS 安装与安全使能**：在 Linux Humble 宿主验证 `regular` / `symlink` 两种 `colcon` 安装；确认使能无旧目标突跳、急停与断连看门狗物理效果后，方可另行开启真实写入路径。
3. **M3 / M6 视觉与整机联调**：实测 Quest 佩戴姿态、`right_thumb_tip`（51.6 mm）与 `left_thumb_tip`（44.0 mm）CAD 差异对对捏的影响、`project_dist`/`escape_dist` 调优及 8 小时长稳。
