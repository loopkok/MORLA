# XHand 双手 CausalGeoRT V3.7 因果时序抗遮挡重定向实施与验证日志

记录时间：2026-12-22。基线提交 `d35dc88`，代码、左右手 V3.7-Full 权重与评测工具链主提交 `ec1126c`（18 files changed，6,990 insertions / 54 deletions）。前序 GeoRT 集成见 [XHAND_GEORT_IMPLEMENTATION_2026-12-17.md](XHAND_GEORT_IMPLEMENTATION_2026-12-17.md)，全过程诊断与实验分析见：

- [Stage 0 实采诊断与第三章技术路线（2026-12-17）](XHAND_STAGE0_DIAGNOSIS_AND_CHAPTER3_ROADMAP_2026-12-17.md)
- [Quest 3 纯净训练集分析、拇指硬限位与捏合幽灵骤弯解法（2026-12-17）](XHAND_CLEAN_TRAIN_ANALYSIS_AND_QUEST3_SOLUTIONS_2026-12-17.md)
- [V1 真机复盘与 V2 零迟滞/运动学升级（2026-12-18）](XHAND_REAL_ROBOT_V1_FEEDBACK_AND_V2_OPTIMIZATION_2026-12-18.md)
- [V2 真机复盘、V3–V3.7 因果自遮挡架构演进与评测规范（2026-12-18 / 2026-12-21 续）](XHAND_V2_REAL_ROBOT_REVIEW_V3_OCCLUSION_DESIGN_AND_EVAL_PROTOCOL_2026-12-18.md)

## 背景与演进总览（V1 → V3.7-Full）

在 `71fa9c0` 接入原版单帧 GeoRT 后，基于 Quest 3 实采与 XHand 真机测试定位到原版 GeoRT 存在跨手型 OOD `Tanh` 饱和、无名指常弯、五指独立 MLP 捏合失准与自遮挡鞭抽等问题，同时 DexPilot 存在 2-DoF 手指“远端先行”失真与自遮挡抽动问题。为此围绕独立训练工程 `CausalHandRetarget` 完成了 6 轮真机闭环迭代，并将最终 **V3.7-Full** 左右手双模型与自包含纯 PyTorch 推理后端正式集成进 MORLA：

| 阶段 | 核心升级内容 | 解决的关键问题与主要量化进展 |
|---|---|---|
| **V1** | 手掌尺度与掌拱不变特征 + 解析可微 URDF FK + 因果时序 Transformer（`T=12`）+ 4 项自监督损失（全指节方向/同帧捏合/胶囊自碰撞/双分支遮挡）+ Quest 3 拇指 $C^1$ 重映射 + 3D 视线先验 | 消除原版 GeoRT OOD 饱和与无名指常弯，跨手型 `0.80×–1.25×` 零衰减；受控遮挡 RMSE 降至 `0.0636 rad`；近远端协调比优于 DexPilot `5.1×` |
| **V2 + Stage A** | 输入重复帧去重与速度域可靠度 + 因果窗缩至 `T=8` + 旋前不变拇指 IP 损失 + 全四指（含小指）接触闭合映射与捏合自适应碰撞解耦 + 右手 `index_bend_joint` 硬件轴向对齐 | 消除 V1 体感拖影；`C3` 拇指 Branch-B 突发回弹清零（`15 → 0`）；`C4` 四指捏合收紧至 `6.1 / 6.2 / 16.0 / 33.9 mm`；食指侧摆行程恢复 `[-4.9°, +16.9°]`（99.1%） |
| **V3** | 双时间尺度时空解耦网络 `CausalRetargetNetV3`（分指 `5×64` Token + 可见度偏置空间注意力 + 带状相对偏置快因果 Transformer `W=8` + 分指可见度门控持久记忆 `VG-GRU` + 4 维捏合意图头）+ Mode 5/6 负向遮挡退化 + `L_thumb_fold` 自由深折 | 遮挡假缝隙漂移降 **-92% ~ -98.5%**；后排指冻结恢复 MAE 降 **-89.2%**（`0.796 → 0.086 rad`）；`Mode 5-Neg` 严格 `0.0%` 误弯；拇指深折 `thumb_rota2 p99` 达 `88.9°` |
| **V3.5** | 零外设多视角翻腕自标定配对监督（51 段真实正/背手翻腕配对）+ 全深度回缩捏合扩充 + `u_view` 安全投影与 `VG-GRU` 门控解耦 | 未见真实手背无名指捏合由 `59.8 mm` 改善至 **`5.2 mm`**（-91.3%），手背小指拉近至 `25.3 mm`，回缩位无名指 p90 改善 -27.5% |
| **V3.6** | 配对数据逐帧净化（清零中途张开毒帧，55 段纯净配对）+ 逆频次均衡采样 + 42% 动态反手释放/起捏合成 + `Mode 7` 反手保真守卫 + `dedup` 安全收敛保护 + 3D 视线射线收紧 + 正手自适应 One-Euro 滤波 | 根除反手直立食指连带误捏（`7.93% → 0.00%`）、反手张开误捏（`pProb=0`）与松手卡死（粘滞 `+75.4 → +3.7 mm`）；正手 `u_ray` 误报由 `33%` 降至 `< 0.7%`，正手滞后全四指快于 DexPilot |
| **V3.7-Full（当前默认）** | 12 点掌背 3D 射线遮挡 `u_palm` + 16 帧因果路径曲折度抖动检测器 `u_flicker` + `u_finger_freeze` 收敛至 3D 射线/掌背遮挡门控 + 背手尺侧分级权重 + 不确定度调制自适应 One-Euro 截止频率 + Mode 8/9 抖动隔离重训 + 12 段定向背手补录（累计 67 段纯净配对） | **Gate 1–8 全绿**：背手 3 Hz 双稳态翻转食指串扰降 **-89%**、中/无名/小指抑抖 **48%–67%**；真实背手 25 s 动态基准无名指/小指峰值误摆降 **-75%**（超阈值误触发 `11.5% / 8.1% → 0.0% / 0.0%`）；全项正手与捏合零退化 |

## 内置模型权重清单（V3.7-Full 左右手双模型）

两份自包含 checkpoint 均采用 `arch="v3_spatiotemporal"`（`478,385` 参数 / `1.82 MB FP32` 网络参数，内含 `hparams`、`model_state_dict` 与 `hand_config`），随 `xhand_retargeting/setup.py` 自动安装至 `share/xhand_retargeting/models/causal_geort/...`：

| 文件（相对 `src/robots/xhand/xhand_retargeting/`） | 字节大小 | SHA-256 |
|---|---:|---|
| `models/causal_geort/xhand_right/last.pth` | `1,944,244`（`1.85 MiB`） | `b47c5046875bde242135f519e010fab6b4593c8bc245debb257cc3a38ab49467` |
| `models/causal_geort/xhand_left/last.pth` | `1,944,116`（`1.85 MiB`） | `e34f9d59cbeabfb84cdae8dc3284db757751410aa69832757378d17610047e7b` |

## 实施范围与关键变化

1. **纯 PyTorch 自包含 CausalGeoRT 推理后端（`xhand_retargeting`）**
   - 新增 [causal_geort_backend.py](../../src/robots/xhand/xhand_retargeting/xhand_retargeting/causal_geort_backend.py)：零 `sapien`、`open3d` 或外部训练仓依赖；`torch` 与可选 ROS 2 位姿监听均延迟导入，保证静态 Catalog 发现与 `preflight` 零 ML/ROS 开销；兼容加载 V1/V2（`v1_causal`）与 V3–V3.7（`v3_spatiotemporal`）权重。
   - 完整内聚 V3.7-Full 确定性前端与安全投影：`compute_palm_view_cos_np`、`compute_sightline_occlusion_detailed_np`（指间射线 + 12 点掌背平面自遮挡 `u_palm`）、`remap_quest3_thumb_workspace_np`（Quest 3 拇指 $C^1$ 保骨长工作空间重映射）、`OnlineReliabilityEstimator`（物理速度域跳变 + 16 帧因果路径曲折度 `u_flicker` + 3D 遮挡门控 `u_finger_freeze` + 背手尺侧分级权重）与 `PerFingerSafetyProjector`（不确定度调制自适应 One-Euro 滤波 + 速度/加速度盒约束 + 重复帧去重收敛保护）。
   - CPU 推理自动设定单线程以避免多进程 OpenMP 争抢，并提供 `outputs_hardware_index_bend` 标记供上游跳过冗余符号翻转。
   - 新增单元测试 [test_causal_geort_backend.py](../../src/robots/xhand/xhand_retargeting/test/test_causal_geort_backend.py)，覆盖左右手加载、开合跟踪、单指尖峰抑制、拇指重映射与 3D 视线遮挡辅助函数、重复帧去重与快速动作零误刹、V3 流式状态复位与遮挡诊断字段校验。

2. **Composable、Web 工作站与 Legacy ROS 2 双链路接入**
   - Composable 控制器与描述符：更新 [retargeting.py](../../src/robots/xhand/morla_xhand_hand/morla_xhand_hand/retargeting.py) 与 [descriptors.json](../../src/robots/xhand/morla_xhand_hand/config/descriptors.json)，将 `retarget_backend` 枚举扩展为 `["dexpilot", "geort", "causal_geort"]`（默认保持 `dexpilot` 不变，保留原版 `geort` 基线），新增 `causal_geort_use_safety`、`causal_geort_thumb_remap`、`causal_geort_use_sightline` 参数及 `web.field_conditions` 条件显隐；透传 `raw_unity` 与 `dt`，按 `outputs_hardware_index_bend` 避免右手 `index_bend_joint` 二次翻转裁剪，`causal_geort` 下默认关闭 `enable_thumb_fix`。
   - Web 工作站 UI 与生产产物：更新 [workcell.ts](../../src/common/morla_web_manager/web/src/lib/workcell.ts) 中英文标签并重新构建 `web/dist/`（[index.html](../../src/common/morla_web_manager/web/dist/index.html) 与 `index-BULDgIVL.js`）。
   - Legacy ROS 2 节点与 Launch：更新 [xhand_dex_retargeting_node.py](../../src/robots/xhand/xhand_retargeting/xhand_retargeting/xhand_dex_retargeting_node.py) 与 [nero_xhand_stack.launch.py](../../src/common/morla_bringup/launch/nero_xhand_stack.launch.py)，支持 `causal_geort` 后端、`/quest3/head_pose` 与 `/quest3/{side}_wrist_pose` 订阅、arming/disarm/epoch/lease/timeout 切换时的状态复位 `_reset_node_retargeter_state`、`causal_geort` 默认 `smoothing_alpha=1.0`（避免与内置自适应 One-Euro 叠加双重滞后）以及 `outputs_hardware_index_bend` 防重复翻转。
   - 更新 [test_retargeting.py](../../src/common/morla_teleop/test/test_retargeting.py)，新增左右手参数化测试 `test_xhand_causal_geort_bundled_both_sides_and_preflight`。

3. **真机排他锁传递与门控状态回传修复（`morla_native_bridge` / `xhand_adapter`）**
   - 更新 [native_ros.py](../../src/robots/native/morla_native_bridge/morla_native_bridge/native_ros.py)：新增 `_resolve_ros2_run_argv()` 直接解析并拉起 `install/<pkg>/lib/<pkg>/<exe>`，修复 `ros2 run` 内部 `subprocess.run(..., close_fds=True)` 关闭 `MORLA_RUNTIME_LOCK_FD` 导致 `LegacyDeviceGuard` 报 `INVALID_RUNTIME_LOCK_DELEGATION` 退出的问题；同时在 gate ACK 等待循环中按 `0.1 s` 周期重发门控标志。
   - 更新 [adapter_node.py](../../src/robots/xhand/xhand_adapter/xhand_adapter/adapter_node.py)：在 `_on_armed` 与 `_on_disarm` 中立即调用 `_publish_status()`，消除真机使能/停止门控 ACK 等待抖动。

4. **只读录制与真机同源评测工具链及 `.gitignore`**
   - 新增 [quest3_stage0_recorder.py](../../tools/quest3_stage0_recorder.py)：只读双订阅 `/quest3/{side}_teleop_events` 与 `/quest3/head_pose`，内置轻量 3D 手部 Web 可视化、实时掌面视角余弦 $c_{\text{view}}$ 绿/黄/红灯提示，支持 Clean-Train、Stage-0、翻腕自标定配对与捏合平移录制配方并导出 `.npz`。
   - 新增 [xhand_ch3_metrics.py](../../tools/xhand_ch3_metrics.py)：纯 NumPy 解析式 XHand URDF FK（与 PyTorch `DifferentiableURDFHand` 50 组随机姿态最大误差 `1.754e-8 m`）、40 对胶囊自碰撞检测、DFDI/捏合/遮挡跳变/编码器 Jerk/电流/触觉/互相关机电滞后统计、Markdown+LaTeX 表与 300-DPI 图表导出。
   - 新增 [xhand_ch3_real_eval.py](../../tools/xhand_ch3_real_eval.py)：`prepare-segments` / `replay`（含 `playback` 租约、1.5 s 软启动、1.0 s 软回零、硬件限位硬截断及 `--dry-run`）/ `record-live`（纯只读闭环试次日志）/ `analyze` / `status` 一体化评测 CLI。
   - 更新 [.gitignore](../../.gitignore)：忽略本地实录数据与历史对照权重目录 `data/stage0_quest3/`、`data/ch3_real_eval/`、`data/ch3_eval_checkpoints/`，防止大型 `.npz` 误入版本库。

## 验证记录（在提交 `ec1126c` 上执行）

### 1. 代码、构建与自动化回归（GPU 机，Ubuntu 22.04 / ROS 2 Humble / Python 3.10 + `torch+cpu`）

| 检查项 | 命令 / 范围 | 结果 |
|---|---|---|
| ROS 2 工作区构建 | `bash scripts/build.sh --mode symlink --packages-select xhand_retargeting morla_xhand_hand xhand_adapter morla_native_bridge morla_bringup morla_web_manager` | **通过（6 packages, `5.79s`）**，`models/causal_geort/xhand_{left,right}/last.pth` 与新 Web bundle 正确链接安装 |
| `pure` 层回归 | `MORLA_PYTHON=/usr/bin/python3 bash scripts/test_composable.sh --layer pure`（含冻结 Profile 黄金哈希与 `test_retargeting.py` 新增左右手用例） | **420 passed, 3 skipped, 1 warning**（`233.02s`） |
| `fake` 层回归 | `MORLA_PYTHON=/usr/bin/python3 bash scripts/test_composable.sh --layer fake` | **39 passed, 1 warning**（`24.03s`） |
| `sim` 层回归（MuJoCo） | `MORLA_PYTHON=/usr/bin/python3 bash scripts/test_composable.sh --layer sim` | **26 passed**（`77.13s`） |
| `xhand_retargeting` 单测 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_DOMAIN_ID=95 /usr/bin/python3 -m pytest -q -p no:cacheprovider src/robots/xhand/xhand_retargeting/test` | **71 passed**（`1.43s`） |
| XHand + Retargeting 合并单测 | `src/robots/xhand/xhand_retargeting/test` + `src/robots/xhand/xhand_adapter/test` + `src/common/morla_teleop/test/test_retargeting.py` | **94 passed**（`9.96s`） |
| Native Bridge 单测 | `src/common/morla_runtime/test/test_native_bridge.py` | **12 passed**（`0.53s`） |
| Web 前端单测与构建 | `npm --prefix src/common/morla_web_manager/web run test:workcell && npm --prefix src/common/morla_web_manager/web run build` | **48 passed / 0 failed**；`tsc -b && vite build` **88 modules**（`1.24s`） |
| 工具脚本语法检查 | `/usr/bin/python3 -m py_compile tools/quest3_stage0_recorder.py tools/xhand_ch3_metrics.py tools/xhand_ch3_real_eval.py` | **通过** |

### 2. 模型量化验收与 Robot 机部署实测摘要

- **按位流式一致性**：在 500 帧真实背手翻腕流式数据上，MORLA `XHandCausalGeoRTBackend` 与独立训练框架 `CausalRetargetRuntime` 输出误差为 **右手 `0.000e+00 rad`、左手 `0.000e+00 rad`**。
- **Robot 机单线程 CPU 实时性**：含全套 `u_palm + u_flicker + 自适应 One-Euro` 前端与安全投影，实测 **右手 `3.500 ms/帧（286 Hz）`**、**左手 `3.451 ms/帧（290 Hz）`**，超过 Quest 3 `84 Hz` 输入频率 `3.4×`。
- **Gate 1–8 全绿摘要**：
  - Gate 1–3（反手防幻觉/跨指独立/防松手粘滞）：反手张开误捏 `pProb = [0,0,0,0]`；直立食指误捏 **`0.00%`（`0/4,691`）**、中指 `0.04%`；松手粘滞降至 **`≤ 1.5 mm`**；`dedup` 收敛误差 `0.01 mm`。
  - Gate 4–6（全 67 段纯净反手配对、正手零误报与零退化）：正手 `u_ray > 0.5` 误报 `≤ 0.70%`，`u_flicker` 最大 `0.014`，正手 `lag = [1, 1, 1, 1]` 帧；`C4` 四指捏合 `6.5 / 6.9 / 8.7 / 24.8 mm`；拇指深折 `thumb_rota2 p99 = 89.9°`；食指外展 `21.9°`；左右手镜像 MAE `2.69°`。
  - Gate 7–8（背手 3 Hz 双稳态翻转与 4 Hz 小指寄生抖动）：3 Hz 翻转食指串扰降 **-89%**（`29.0° → 3.2°`），中/无名/小指抑抖 **48%–67%**；12 段真实背手弯曲中指/小指 MAE 分别降 **-43.5% / -51.4%**；25 s 真实动态基准下静止无名指/小指峰值误摆暴降 **-75%**（`47.8° → 11.8°`、`32.8° → 8.3°`，超阈值误触发率由 `11.5% / 8.1%` 均清零至 **`0.0%`**），同时活动食指保持 `72.4°` 满幅跟手。

## 使用方式

- **Composable / Web 工作站**：在 `morla.xhand.hand`（`side: left` 或 `right`）设备参数中将 `retarget_backend` 切换为 `causal_geort`，按需配置 `geort_device`（默认 `cpu`）以及 `causal_geort_use_safety`、`causal_geort_thumb_remap`、`causal_geort_use_sightline`（默认均为 `true`）。
- **ROS 2 Launch（单手 / 双手混跑）**：
  - 单右手：`ros2 launch morla_bringup nero_xhand_stack.launch.py profile_id:=nero_right_xhand mode:=sim retarget_backend:=causal_geort`
  - 双手同启：`ros2 launch morla_bringup nero_xhand_stack.launch.py profile_id:=nero_dual_xhand mode:=sim retarget_backend:=causal_geort`
  - 双手混跑：`ros2 launch morla_bringup nero_xhand_stack.launch.py profile_id:=nero_dual_xhand mode:=sim left_retarget_backend:=dexpilot right_retarget_backend:=causal_geort`
- **只读录制与真机评测工具**：
  - 录制器：`/usr/bin/python3 tools/quest3_stage0_recorder.py --side right --port 8765`
  - 同源评测：`/usr/bin/python3 tools/xhand_ch3_real_eval.py {prepare-segments|replay|record-live|analyze|status}`

## 未覆盖边界与回退方式

- **物理可观测性边界**：当手背持续完全朝向头显（`c_view ≈ -0.95`）超过数秒且 Quest 3 对单根孤立弯曲手指持续输出纹丝不动的绝对笔直、同时无先导速度与邻指协同线索时，属于纯单目/头显视觉的零互信息盲区；模型将安全保持上一次可信姿态而不做虚假幻觉猜测，该场景需结合辅助视角相机或指端触觉闭环（第 4 章）突破。
- **待后续采集边界**：`tools/xhand_ch3_real_eval.py` 已在隔离域回环与 robot 机命令空间 `--dry-run` 验证通过，正式真机开环回放（表 3.3 实测电流/编码器滞后）与 T1–T6 真人闭环试次（表 3.4）待按需在真机工位执行并本地产出至被忽略的 `data/ch3_real_eval/` 目录。
- **回退方式**：默认 `retarget_backend` 仍为 `dexpilot`，原版 `geort` 完整保留，无需改代码即可在 Web 或 Launch 参数中即时切换；整批代码回退可执行 `git revert ec1126c` 并重新运行 `bash scripts/build.sh --mode symlink`。
