# XHand 右手 GeoRT 神经网络重定向实施与验证日志

记录时间：2026-12-17。基线提交 `b78430f`，代码与权重集成主提交 `71fa9c0`（14 files changed，851 insertions / 63 deletions）。依赖说明见 [xhand-retargeting.md](../../dependencies/xhand-retargeting.md)，接入规范见 [设备移植与接入指南](../device_integration_guide.md)。

## 背景与目标

MORLA 原有 XHand 遥操链路在 Composable 主链路与 Legacy ROS 2 Profile 链路中均仅支持基于优化器的 DexPilot（`dex_retargeting`）。本次将基于 `facebookresearch/GeoRT` 针对 `xhand_right.urdf` 训练得到的神经网络重定向模型集成进 MORLA，使两条遥操链路均可按手部侧别显式切换 `dexpilot` / `geort`，同时保持默认行为、冻结 Profile 哈希与静态插件发现规则不变。

## 训练来源与内置权重清单

模型在 GPU 机 `~/loopkok/GeoRT` 中基于 `human_alex.npy`（3,498 帧 Manus 手套 21 点人手数据）与 `xhand_right.urdf`（经核验与 `xhand_description/urdf/xhand/xhand_right.urdf` 运动学拓扑及 12 关节上下限完全一致）训练完成：

- FK 代理网络：100k 采样、200 epoch，平均指尖预测误差 **2.65 mm**。
- IK 重定向网络：200 epoch，最终运动方向余弦相似度 **0.8883**。
- 内置至 `xhand_retargeting` 包的推理产物：

| 文件（相对 `src/robots/xhand/xhand_retargeting/`） | 大小 | SHA-256 |
|---|---|---|
| `models/geort/xhand_right/last.pth` | 380 KB | `e5eb72cd6d396699a785715a94124ccdf2ae8bab078052444059cb4ae84b4f42` |
| `models/geort/xhand_right/config.json` | 3.2 KB | `d9d3e3e5c4cb573c99ba9b0d08ed61296cf02e67500fe2520ce938c89156d439` |

## 实施范围与关键变化

1. **纯 PyTorch 内聚推理后端与资源打包（`xhand_retargeting`）**
   - 新增 [geort_backend.py](../../src/robots/xhand/xhand_retargeting/xhand_retargeting/geort_backend.py)：实现 `XHandGeoRTBackend`、`parse_geort_config` 与 `resolve_geort_artifacts`，零依赖 `sapien`、`open3d` 或外部 `GeoRT` 仓库；构造实例时才延迟导入 `torch`，确保静态发现与 `preflight` 绝不触发 `torch` 导入。
   - 默认推理设备为 `cpu`（兼容系统 Python 3.10 + ROS 2 Humble `torch+cpu` 环境，同时支持 `cuda` / `auto`）；通过 `resolve_plugin_resource("xhand_retargeting", "models/geort/xhand_{side}/...")` 加载内置权重，支持外部目录覆写；对尚无内置权重的左手（`side="left"`）采取 fail-loud 策略，直接抛出 `FileNotFoundError`，不静默回退到 DexPilot 或误用右手权重。
   - 更新 [setup.py](../../src/robots/xhand/xhand_retargeting/setup.py)，将 `models/**/*` 安装至 `share/xhand_retargeting/models/...`。

2. **精准对齐 GeoRT Canonical 坐标系（`xhand_retargeting/preprocess.py`）**
   - 保留原有 `preprocess_xhand_landmarks`（DexPilot 路径）不变；新增 [preprocess_xhand_geort_landmarks](../../src/robots/xhand/xhand_retargeting/xhand_retargeting/preprocess.py)，输出 `1.0x` 无拉伸的 GeoRT Canonical 局部系（手腕原点、`+X` 掌法向、`+Y` 右手掌心向拇指、`+Z` 掌心向中指），剥离 DexPilot 专有的 `1.05x` 缩放与 `legacy_xhand_pinky` 小指拉伸，并完整保留 `input_basis` 绑定覆写语义。与 GeoRT 训练预处理逐元素对齐误差 `< 1e-12`。

3. **Composable 控制器与静态 Web 描述符（`morla_xhand_hand` / `morla_web_manager`）**
   - 更新 [retargeting.py](../../src/robots/xhand/morla_xhand_hand/morla_xhand_hand/retargeting.py)：`XHandRetargetController` 支持 `retarget_backend`（默认 `dexpilot`，可选 `geort`）与 `geort_device`（默认 `cpu`）；保持 12 关节按名严格映射、`index_bend_sign`（右手默认 `-1.0`）与限位裁剪；`enable_thumb_fix` 在 `geort` 下默认关闭（显式配置除外）；`preflight()` 按所选后端静态检查依赖（`geort` 检查 `xhand_retargeting` + `torch`，不再强依赖 `dex_retargeting`）。
   - 更新 [descriptors.json](../../src/robots/xhand/morla_xhand_hand/config/descriptors.json)：`morla.xhand.hand` 的 `retarget_backend` 枚举更新为 `["dexpilot", "geort"]`（默认 `dexpilot`），新增 `geort_device`（`["cpu", "cuda", "auto"]`，默认 `cpu`），并在 `web.field_conditions` 中配置条件显隐（选 `geort` 显示 `geort_device`、隐藏 `preprocess_mode`；选 `dexpilot` 反之）。
   - 更新 [workcell.ts](../../src/common/morla_web_manager/web/src/lib/workcell.ts) 中英文标签并重新编译前端产物 `web/dist/`。

4. **Legacy ROS 2 节点与 Launch 集成（不修改冻结 Profile YAML）**
   - 更新 [xhand_dex_retargeting_node.py](../../src/robots/xhand/xhand_retargeting/xhand_retargeting/xhand_dex_retargeting_node.py)：新增 ROS 参数 `retarget_backend`、`geort_model_dir`、`geort_checkpoint_file`、`geort_device`，保留全部话题契约、`PolicyLease`、arming/epoch/新鲜度守卫、`urdf_values_to_hardware`、限位裁剪与 EMA 平滑。
   - 更新 [nero_xhand_stack.launch.py](../../src/common/morla_bringup/launch/nero_xhand_stack.launch.py)：新增 `retarget_backend`、`left_retarget_backend`、`right_retarget_backend`、`geort_model_dir`、`geort_device` 启动参数，支持单右手 `geort` 或双手混跑（如左手 `dexpilot` + 右手 `geort`），不触碰任何冻结 legacy profile YAML。

## 验证记录（在提交 `71fa9c0` 上执行）

说明：以下验证均在 GPU 机（Ubuntu 22.04，ROS 2 Humble，系统 `/usr/bin/python3` 3.10.12 + `torch 2.12.0+cpu` + `mujoco 3.12.0` + Node v22.22.3）上完成，未连接实体 XHand 或实机 Quest 3 头显。

| 检查项 | 命令 / 范围 | 结果 |
|---|---|---|
| ROS 2 工作区构建 | `bash scripts/build.sh --mode symlink --packages-up-to morla_bringup morla_xhand_hand xhand_retargeting morla_web_manager xhand_description morla_teleop`（含更新 `web/dist` 后复建 `morla_web_manager`） | **通过**，`share/xhand_retargeting/models/geort/xhand_right/` 与新前端 bundle 均正确安装 |
| `pure` 层回归 | `MORLA_PYTHON=/usr/bin/python3 bash scripts/test_composable.sh --layer pure`（含冻结 Profile 黄金哈希校验与 `test_retargeting.py` 新增 GeoRT 用例） | **418 passed, 3 skipped, 1 warning**（`223.54s`） |
| `fake` 层回归 | `MORLA_PYTHON=/usr/bin/python3 bash scripts/test_composable.sh --layer fake` | **39 passed, 1 warning**（`24.03s`） |
| `sim` 层回归（MuJoCo） | `MORLA_PYTHON=/usr/bin/python3 bash scripts/test_composable.sh --layer sim` | **26 passed**（`74.83s`） |
| XHand ROS 2 包单测 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_DOMAIN_ID=95 /usr/bin/python3 -m pytest -q -p no:cacheprovider src/robots/xhand/xhand_retargeting/test src/robots/xhand/xhand_adapter/test`（含新增 `test_geort_backend.py`） | **77 passed**（`1.32s`） |
| `morla_core` 独立进程 ROS 单测 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_DOMAIN_ID=95 /usr/bin/python3 -m pytest -v -p no:cacheprovider src/common/morla_core/test/test_profiles.py src/common/morla_core/test/test_resource_locator.py` | **16 passed**（`1.62s`） |
| 安装态节点 / Launch / 静态发现端到端校验 | 安装态 `default_catalog()` / `compile_system` / `controller_availability`（校验零 `torch` 导入）、`install_retargeting`、Live `rclpy` `XHandDexRetargetingNode`、`nero_xhand_stack.launch.py` 参数求值 | **全部通过**；ROS 节点实发 `JointState` 与后端偏差 `0.00e+00`，左手 `geort` 正确抛出 `FileNotFoundError` |
| CPU 推理吞吐与数值一致性 | `human_alex.npy` 全量 3,498 帧离线基准 | CPU 推理 **0.473 ms/帧（2,114 Hz）**，全帧有限且在限位内；Composable 路径与直调 GeoRT 最大误差 **`0.00e+00 rad`** |
| Web 前端单测与构建 | `npm --prefix src/common/morla_web_manager/web run test:workcell && npm --prefix src/common/morla_web_manager/web run build` | **48 passed / 0 failed**；`tsc -b && vite build` **88 modules**（`1.23s`） |

## 使用方式

- **Composable / Web 工作站**：在 `morla.xhand.hand`（`side: right`）设备参数中将 `retarget_backend` 切换为 `geort`，按需设置 `geort_device`（默认 `cpu`）。
- **ROS 2 Launch（单右手 / 双手混跑）**：
  - 单右手：`ros2 launch morla_bringup nero_xhand_stack.launch.py profile_id:=nero_right_xhand mode:=sim retarget_backend:=geort`
  - 双手混跑：`ros2 launch morla_bringup nero_xhand_stack.launch.py profile_id:=nero_dual_xhand mode:=sim left_retarget_backend:=dexpilot right_retarget_backend:=geort`

## 未覆盖边界与回退方式

- **未覆盖边界**：
  - **真机与实时 Quest 3 验收未执行**：本轮仅完成算子、MuJoCo 仿真、安装态 ROS 2 节点和 Web 构建验证；真实 XHand 硬件连接、Quest 3 实时追踪输入与 `human_alex.npy`（Manus 手套）间的骨架域差异、右手 `index_bend_sign=-1.0` 及拇指对掌幅度需先在 `mode:=sim` 实时手势核对后再上实机。
  - **左手 GeoRT 模型暂未训练内置**：当前仅内置 `models/geort/xhand_right/`；左手保持默认 `dexpilot`，后续补训左手模型后将 `last.pth` 与 `config.json` 放入 `models/geort/xhand_left/` 并重新构建即可启用。
  - **GPU（CUDA）推理路径未在系统 ROS Python 中实测**：GPU 机系统 `/usr/bin/python3` 安装的是 `torch 2.12.0+cpu`；CPU 推理已达 2,114 Hz 满足实时控制要求，如使用 `geort_device=cuda` 需在对应 CUDA Python 环境复验。
- **回退方式**：默认 `retarget_backend` 仍为 `dexpilot`，无需改动代码即可随时切回；如需整批代码回退，执行 `git revert 71fa9c0` 并重新运行 `bash scripts/build.sh --mode symlink` 即可，不影响任何冻结 Profile 或已有采集数据。
