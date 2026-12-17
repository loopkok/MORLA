# 机器人描述资产统一实施与验证日志

记录时间：2026-12-17。基线提交 `72be360`，代码与资产迁移主提交 `de4870c`（556 files changed）。对应计划见 [统一计划](ROBOT_DESCRIPTION_UNIFICATION_PLAN.md)，外部组件协议见 [外部组件接入计划](EXTERNAL_COMPONENT_OPTIMIZATION_PLAN.md)，接入规范见 [设备移植与接入指南](../device_integration_guide.md)。

## 实施范围与关键变化

1. **独立描述包与统一模型索引（33 条模型）**
   - Astral（`astral_description`，11 项）、CR5（`cr5_description`，2 项）、Nero（`nero_description`，2 项单臂独立 URDF）、Nero/XHand 固定工作站（`xnero_workstation_description`，4 项）、Wuji（`morla_wuji_description`，6 项）与 XHand（`xhand_description`，4 项）的 URDF、MJCF、网格、启动与标定脚本迁入各自描述包。
   - FR3（`fr3_description`，2 项）与 MMK2（`mmk2_description`，2 项）沿用现有包并接入 `models.json`；各描述包通过 `ament_index`（`morla_models`）注册清单，由公共 [models.py](../../src/common/morla_core/morla_core/plugins/models.py) 的 `model_catalog` 汇总，命令行 `morla-runtime --models` 可查询（33 条记录，0 诊断错误）。

2. **静态设备描述与工厂下沉组件包**
   - `morla_astral_robot`、`morla_nero_robot`、`morla_wuji_hand`、`morla_xhand_hand` 各自持有 `config/descriptors.json`（含 `web` 元数据与手部重定向控制器）及 `resource/morla_components_index/`。
   - Wuji 与 XHand 重定向采用设备侧控制器工厂（`retargeting.py` 与 `controller_entry_points.json`）；公共 `morla_core/plugins/data/` 下的 `controllers.json`、`geometry_metadata.json`、`joint_metadata.json` 与 `web_metadata.json` 移除具体品牌机械臂与灵巧手的内置静态表。

3. **公共场景构建、资源兼容与冻结基线**
   - 公共 MuJoCo 场景构建抽离至 [composable_scene.py](../../src/common/morla_runtime/morla_runtime/composable_scene.py)，`robot_description/scripts/composable_scene.py` 保留转发入口。
   - [resource_locator.py](../../src/common/morla_core/morla_core/resource_locator.py) 提供 `legacy_asset_owner` 与 `resolve_plugin_resource`，通过各描述包 `legacy_assets.txt`（`morla_legacy_assets`）将历史 `robot_description` 路径及 `package://robot_description/` 请求转发至所属包；已冻结描述符中的 `geometry.simulation.package: "robot_description"` 与历史 URDF URI 保留不变以维持既有装配与资产哈希稳定，`robot_description` 保留 [check_assets.py](../../src/robot_description/scripts/check_assets.py) 及源码/安装兼容视图。

4. **收尾清理与关联测试修复（纳入 `de4870c`）**
   - 清理 `src/` 下遗留的 12 个 `* 2*` 重复文件/软链（含失效软链 `src/robot_description/urdf/nero 2`）及根目录未跟踪的 `MUJOCO_LOG.TXT`，并在 `.gitignore` 中忽略 `MUJOCO_LOG.TXT`。
   - 修复 [workcell.test.mjs](../../src/common/morla_web_manager/web/test/workcell.test.mjs) 对迁出组件包 `descriptors.json`（`morla.nero.arm`、`morla.xhand.retarget` 等）的加载。
   - 修复 [test_teleop_events.py](../../src/common/morla_input/test/test_teleop_events.py) 在缺少 `rclpy` 等 ROS 包的 `pure` 层环境导入失败问题（仅在 `ModuleNotFoundError` 时临时注入轻量 stub 并恢复 `sys.modules`，避免干扰同进程 `pytest.importorskip("rclpy")`）。
   - 更新 `xnero_mujoco_sim` 测试（[test_sim_node_tactile.py](../../src/robots/nero/xnero_mujoco_sim/test/test_sim_node_tactile.py)、[test_mjcf_asset.py](../../src/robots/nero/xnero_mujoco_sim/test/test_mjcf_asset.py)）解析 `DESC_PKG` / `xnero_workstation_description`；移除 `morla_fr3_driver/descriptor.json` 仿真配置多余的 `robot_description` 依赖，并将 `test_fr3_sim.py` 与 `test_plugin_discovery.py` 切回 `morla_runtime.composable_scene`。

5. **CI 与安装布局检查**
   - [.github/workflows/composable.yml](../../.github/workflows/composable.yml) 新增 `description-install` 任务（`ros:humble-ros-base`），分别以普通安装与 `--symlink-install` 构建描述与机器人包，校验 `check_assets.py`（普通安装无软链检查）及 `morla_runtime.cli --models` 不少于 33 个模型且无诊断错误。

## 验证记录（在提交 `de4870c` 上执行）

说明：以下全量代码、仿真与构建验证均在 `de4870c`（macOS，Anaconda Python 3.13.5 + Node 22.22.2，无 ROS Humble / 无实体硬件）上执行，随后仅新增本文档并更新索引与 [变更日志](../../CHANGELOG.md)（未修改任何代码或资产文件）。

| 检查项 | 命令 / 范围 | 结果 |
|---|---|---|
| `pure` 层回归 | `MORLA_PYTHON=/opt/anaconda3/bin/python3 bash scripts/test_composable.sh --layer pure -rs --durations=5` | **416 passed, 3 skipped, 1 warning**（`579.60s`） |
| `fake` 层回归 | 同上 `--layer fake -rs` | **39 passed, 1 warning**（`58.92s`） |
| `external` 层回归 | 同上 `--layer external -rs` | **1 passed, 1 warning**（`17.52s`） |
| `sim` 层回归 | 同上 `--layer sim -rs`（含 [test_description_packages.py](../../src/robot_description/test/test_description_packages.py)、CR5/FR3 仿真与 `composable_scene`） | **26 passed**（`255.95s`） |
| `web` 层回归 | 同上 `--layer web -rs` | **21 passed, 1 warning**（`79.13s`） |
| `learning` 层回归 | 同上 `--layer learning -rs` | **9 passed**（`6.89s`） |
| Profile / 坐标 / MMK2 遥操专项 | `pytest`：`test_profiles.py`、`test_coordinates.py`、`test_resource_locator.py`、`test_nero_coordinate_equivalence.py`、`morla_mmk2_teleop/test/test_cartesian.py` | **40 passed**（`111.99s`） |
| XNero MJCF 纯 XML 检查 | `pytest -q --noconftest src/robots/nero/xnero_mujoco_sim/test/test_mjcf_asset.py`（跳过缺 `rclpy` 的目录 `conftest.py`） | **10 passed**（`3.34s`） |
| Web 前端单测与生产构建 | `npm --prefix src/common/morla_web_manager/web run test:workcell` 与 `run build` | **48 passed / 0 failed**；`tsc -b && vite build` **88 modules** 通过 |
| 运行时模型目录 | `python3 -m morla_runtime.cli --models` | `rc=0`，**33 models**，`diagnostics: []` |

- **`pure` 层 3 项 skip 明细**：`test_parser_properties.py:6` 缺少 `hypothesis`（1 项）；`morla_epg_driver/test/test_epg_driver.py:73` 与 `:221` 缺少 `jodellSdk.jodellSdkDemo`（2 项）。
- **测试层存在重叠**：`test_composable.sh` 中 `web` 与 `fake`/`learning` 存在交叉覆盖（如 `test_plugin_discovery.py`、`test_composable_api.py`、`test_composable.py`），不得将各层通过数直接相加充当独立用例总数。

## 未覆盖边界与回退方式

- **未在本地覆盖的范围**：
  - 本机为 macOS，无 `colcon` / ROS Humble 安装前缀，无法本地执行 `description-install` 完整布局验收；此前直接按源码路径运行 `check_assets.py` 未能正常退出（受无 ROS 前缀与 `ament_index` 环境限制已手动中止），Ubuntu ROS Humble `regular` / `symlink` 安装与 `check_assets.py` 需由 GitHub CI 或 Linux ROS 主机完成验证。
  - 依赖 `rclpy` 的节点级用例（如 `xnero_mujoco_sim/test/test_sim_node_tactile.py`、`morla_input/test/test_quest_raw_unity.py`）在本机跳过；物理机械臂/灵巧手连接、使能、停止与实机遥操未在本轮验收。
  - `morla_mmk2_*` 未改动 `robot_description` 资产链路，隔离 wheel 发现与录制已由 `external` 层验证。
- **回退原则**：按标准 `git revert <commit>` 回退对应提交前，应先停止活动会话并退出托管输入进程，不修改历史冻结 Profile 或覆盖已有 HDF5 标定/采集数据。
