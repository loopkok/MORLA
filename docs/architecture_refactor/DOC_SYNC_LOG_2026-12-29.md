# 外部设备接入规范文档源码对齐日志（2026-12-29）

记录时间：2026-12-29。核对基线提交：`5d5f914`（2026-12-27）。本轮仅更新文档、索引与变更日志，**无任何代码、配置或资产改动**，不改变任何设备的软硬件验收状态。

## 背景

2026-11-16 至 2026-12-27 期间，MORLA 主线先后落地了五轮公共层与设备包演进：

1. `781f2f2`（2026-11-16）：MMK2 公共层审计与四项回撤（`CartesianController.step_cap` 默认恢复为 `False`、`web.per_device_work_position` 与解算器 `method_label` 去品牌、`cadence_probe` 默认关闭、Quest 双手说明）。
2. `8a01053`（2026-11-18）：独立 Python wheel 插件发现（`morla_plugin.json`）、`port_roles` 多路相机预览、`sample_fields`（`named_fields_v1`）结构化 HDF5 落盘与外部 wheel `configuration_schema` 的 `jsonschema` 校验。
3. `87e87f2`（2026-11-18）：Web 新会话默认 `diagnostic_mode='summary'`，跳过逐帧快照与成功回执，可按需切回按秒采样、逐帧排障或关闭。
4. `de4870c`（2026-12-08 / 12-17）：机器人描述资产与设备元数据归位各自组件/描述包（`morla_models` / `models.json`、`morla_runtime/composable_scene.py`、XHand/Wuji 重定向下沉与 `morla.controller_dependencies`）。
5. `71fa9c0` → `9dd1cd3`（2026-12-17 ~ 12-27）：XHand 扩展 `geort` 与 `causal_geort`（V4-Full 双向特权蒸馏）后端，以及 `morla_native_bridge` 直接解析安装态可执行文件以保持 `MORLA_RUNTIME_LOCK_FD` 继承。

上述变更此前主要记录在各阶段日志与 `CHANGELOG.md` 中，主入口规范文档存在多处滞后或与现行源码冲突的表述，本轮逐项对照源码完成回写。

## 更新清单

| 文件 | 主要同步内容 |
|---|---|
| [docs/device_integration_guide.md](../device_integration_guide.md) | 基线同步至 `5d5f914`；修正 §5.1 `step_cap` 默认 `False` 行为；更新 §1.1/§5.4 独立描述包（`morla_models`）与 `morla_runtime/composable_scene.py` 归属；补充 §4.2/§4.3 `port_roles`/`sample_fields`/`release()`/`stop_wait_s`/`diagnostics`/`trace_feedback`；更新 §5.3 下沉重定向与 XHand `geort`/`causal_geort`；修正 §8.1/§12.10 多字段传感器已贯通 HDF5；更新 §7.1 多路相机预览、§11.3 `--layer external`/`--layer web`/`--models`、§12.6/§13 FR3/MMK2/外部 wheel 入口与文末 Web 诊断默认摘要模式。 |
| [docs/architecture_refactor/SDK.md](SDK.md) | §三补充 `release()`、`stop_wait_s` 与 `diagnostics`/`trace_feedback` 并对齐网关实际检查范围；§四移除与当前 Runtime 冲突的旧 session/token/epoch/TTL 网关必测拒绝项；§五同步设备侧 `morla.controllers`/`morla.controller_dependencies`、`morla_models` 与 `morla.simulation_scenes`；§六注明外部 wheel `jsonschema` 校验及 `verify_resolved` 当前非自动门禁；修正重复 `## 七、` 为 `## 八、`。 |
| [docs/integrations/PLUGIN_DRIVEN_PORTING.md](../integrations/PLUGIN_DRIVEN_PORTING.md) | 同步 `morla_core/plugins/data/` 现已清空历史品牌机器人元数据（仅保留通用输入/相机/测试执行器）；补充 `web.per_device_work_position`、解算器 `method_label`、`port_roles`/`sample_fields`、`morla_models` 及 `morla_runtime/composable_scene.py`。 |
| [README.md](../../README.md) | 更新组合路径现状至 `2026-12-27` 与最新分层测试基线；补充独立 wheel 示例、MMK2、描述资产统一与 XHand CausalGeoRT V4-Full 入口；更新 `Workspace layout` 补齐全部 `src/robots/*` 平台及 `src/robot_description` 兼容视图说明。 |
| [src/common/morla_runtime/README.md](../../src/common/morla_runtime/README.md) | 补充 `morla_plugin.json`/`plugin_distribution`/`morla_models`、`diagnostics`/`trace_feedback`、`stop_wait_s`、子进程锁 FD 直接可执行拉起说明，以及 Web 默认 `diagnostic_mode='summary'`。 |
| [docs/README.md](../README.md) | 补充外部 wheel 示例与实施日志、MMK2 公共层审计、Web 诊断变更及本同步日志索引。 |
| [docs/integrations/ROBOT_PORTING_WORKSHEET.md](../integrations/ROBOT_PORTING_WORKSHEET.md) | §4 核对项补充 `morla_plugin.json`、`models.json`（`morla_models`）、`port_roles`/`sample_fields` 与显式 `step_cap: true` 检查。 |
| [docs/integrations/FR3_PORTING_TUTORIAL.md](../integrations/FR3_PORTING_TUTORIAL.md) | §7 补充 2026-11-18 外部 wheel 插件与 2026-12-17 独立描述包统一进展说明，保留历史教程正文不变。 |

## 校验与边界

- **对照源码核验**：逐项核对 `morla_core/plugins/{registry,manifest_loader,models,web_metadata}.py`、`morla_core/contracts/{component,port_roles}.py`、`morla_core/composition/compiler.py`、`morla_runtime/{session,plugins,sim_mujoco}.py`、`morla_teleop/{kinematics,controllers,retargeting}.py`、`morla_input/{ros_sources,standard_source}.py` 与 `morla_web_manager/composable_service.py`。
- **格式与链接检查**：`git diff --check` 无空白/格式错误；脚本扫描全部修改文档中的本地相对链接全部有效（0 失效）。
- **边界声明**：本轮为纯文档同步，未运行新增构建/pytest/ROS/实机测试，不扩大任何软硬件验收结论。
