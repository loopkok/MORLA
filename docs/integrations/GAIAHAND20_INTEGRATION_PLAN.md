# 星际光年 GaiaHand 20（左右手）MORLA 接入路线与实施规范

> **文档基线**：MORLA `f71acc5`（2026-12-29），依据 [设备移植与接入指南](../device_integration_guide.md)、[组件 SDK](../architecture_refactor/SDK.md)、[插件声明驱动规范](PLUGIN_DRIVEN_PORTING.md) 与 [新设备移植工作单](ROBOT_PORTING_WORKSHEET.md) 编写。
>
> **原始资料审计范围**：桌面 `星际光年/` 目录下的 `02.HandSDK`（`handsdk` v1.1.1 / v1.0.0 二进制 wheel 与 `example/gaiahand_example.py`）、`03.URDF/gaiahand20_left`、`03.URDF/gaiahand20_right`、`04.Maintenance Tool/GaiaHand/更新记录.md` 与 `05.Firmware/GaiaHand/`。
>
> **状态声明**：本文为接入架构设计、源码级差异审计与分阶段实施手册，**不代表任何软件、仿真或实体手能力已通过验收**。当前全部阶段状态均为 `NOT_RUN`。

---

## 目录

1. [厂商资料深度审计与前置风险](#1-厂商资料深度审计与前置风险)
2. [MORLA 架构映射与包边界设计](#2-morla-架构映射与包边界设计)
3. [核心契约：关节、坐标、端口与生命周期](#3-核心契约关节坐标端口与生命周期)
4. [分阶段接入路线图（M0–M6）](#4-分阶段接入路线图m0m6)
5. [关键交付件与代码配置骨架](#5-关键交付件与代码配置骨架)
6. [必测反例与验收矩阵](#6-必测反例与验收矩阵)

---

## 1. 厂商资料深度审计与前置风险

在写第一行驱动代码前，已对桌面 `星际光年/` 内的 SDK 与左右手 URDF 做静态审计，发现以下必须提前处理的技术事实与风险。

### 1.1 HandSDK 审计（`02.HandSDK`）

| 审计项 | 核实结果 | 对 MORLA 接入的影响 |
|---|---|---|
| 包名与导入名 | PyPI 分发名 `handsdk`，但**顶层 Python 导入模块为 `hand`**（`from hand import create_hand, HandSide`） | `HandSDK版本说明.md` 中“安装后 `import handsdk`”为厂商文档笔误；`preflight` 依赖探针必须检查 `hand` 而非 `handsdk` |
| 产物形态 | 全量 Cython 编译 `.so`（无纯 Python 源码），附带 `libslcan_core.so`、`libusbcan.so`、`libcontrolcanfd.so` 等二进制库 | 遵循 [设备接入指南 §4.1](../device_integration_guide.md#41-推荐交付目录)：**不将 `.whl`/`.so` 提交入 MORLA 仓库**；在部署环境 `pip install` 并把文件名、版本与 SHA-256 记入 `PROVENANCE.json` |
| 许可证与再分发 | Wheel `METADATA` 标 `MIT License`；URDF `package.xml` 标 `BSD`，但 `README.zh.md` 声明商业授权与再分发需联系 `support@stellarobotic.com` | 内部开发按外部安装库使用；对外发布前须书面确认二进制 SDK 与 STL/URDF 再分发许可 |
| 目标版本与自由度 | 明确以 **`gaia20`（16 主动关节 + 4 被动联动 = 20 DoF）** 为主线；`gaia`（15 关节）已停止维护 | 只接入 `gaia20`，不兼容已废弃的 15 关节分支 |
| Python 依赖 | `pyserial>=3.5`, `numpy>=1.19,<3`, `typing-extensions>=4.6`, `scipy>=1.10,<2` | 与 ROS 2 Humble（Ubuntu 22.04，Python 3.10）兼容 |
| 通信与波特率 | ① 无主板串口：`baudrate=230400`；② 带主板串口：`baudrate=921600, has_main_board=True`；③ SLCAN/CAN：`use_slcan=True, has_main_board=True`（`slcan_arbitration_bitrate=1000000`, `slcan_data_bitrate=2000000`）；另维护工具 v1.6.6 提及默认波特率改 500000 | 须按实际硬件与固件（`GaiaMaster2_v008/v009.hex`）将连接模式、串口路径和波特率显式参数化，不在代码里写死 |
| 控制/反馈核心 API | `create_hand("gaia20", side, ...)`、`connect()`、`is_connected()`、`close()`、`enable_all_motors_broadcast(bool)`、`config_pos_lpf_lv(device_id=255, level=0..5)`、`move_joints_pos(list_16, speed=..., use_broadcast=True)`、`get_joint_positions(sync=...)`、`get_joints_pos_vel(timeout=...)`（键 `3/4`=右/左位置 rad，`5/6`=右/左速度 rad/s）、`get_motor_status(motor_id=None, sync=True, timeout=...)`、`get_joint_limits()`、`emergency_stop()`、`hand_zero()` | 位置与速度天然为 SI 单位（`rad`、`rad/s`），但 `get_motor_status` 的 `angle` 为度（`°`），严禁混用 |

#### 平台覆盖缺口（关键风险）

| 目标平台 | 目录内可用 Wheel（SHA-256 前 16 位） | 状态与风险 |
|---|---|---|
| **Ubuntu 22.04 x86_64（ROS 2 Humble / Python 3.10）** | `handsdk-1.1.1-cp310-cp310-manylinux_2_35_x86_64.whl`（`903faa2e6fc9f958`） | **推荐主机环境**，含最新 v1.1.1 API |
| Ubuntu 22.04 x86_64（Python 3.12） | `handsdk-1.1.1-cp312-cp312-manylinux_2_35_x86_64.whl`（`3212adbd6cc165ad`） | 仅用于离线 Python 环境，不匹配 ROS Humble 系统 Python 3.10 |
| **Linux ARM64 / Jetson（Ubuntu 22.04, glibc 2.35）** | 仅 `v1.0.0`：`ubuntu18/handsdk-1.0.0-cp310-cp310-manylinux_2_24_aarch64.whl`（`60f330418646e9c2`）；另有一份 `manylinux_2_38_aarch64`（`5876da7dc72b123d`） | **高风险**：`manylinux_2_38` 无法在 Ubuntu 22.04（glibc 2.35）安装；`v1.0.0` 可能缺少 `v1.1.x` 新增的 `get_joints_pos_vel` / `joint_limit` 接口。若要部署在 Jetson，须向厂商索取 `v1.1.1` `manylinux_2_35_aarch64`（或 `manylinux_2_24_aarch64`） |
| macOS（开发机） | 无 macOS wheel | 仅运行 `fake` / `sim`；`morla_gaiahand_driver` 必须延迟导入 `hand`，保证发现与离线回归零依赖 |

#### 必须在 M1 真机上实测确认的 7 项 SDK 未知行为

由于 `handsdk` 为闭源编译 `.so`，以下行为无法静态读取，**在未实测前按“未知/不安全”处理**：

1. **反馈新鲜度依据**：`get_joint_positions(sync=False)` 返回纯列表且不带硬件时间戳，断线/单电机离线时是否持续返回旧缓存？必须核实 `get_joints_pos_vel(timeout=...)` 与 `get_motor_status()` 在断流时是否返回 `None`/超时/置 `online=False`。
2. **使能副作用**：`enable_all_motors_broadcast(True)` 是否会立刻执行板端残留旧目标导致手指突跳？
3. **急停 vs 失能物理效果**：`emergency_stop()` 与 `enable_all_motors_broadcast(False)` 是卸力自由垂落、阻尼保持还是锁死制动？返回 `True` 是仅表示发送成功还是已收到固件 ACK？
4. **通信看门狗（Watchdog）**：主机停止发送或进程被 `SIGKILL` 后，手端固件是保持当前位置还是超时卸力？
5. **阻塞与线程安全**：串口拔插或 SLCAN 卡死时，`connect()`/`move_joints_pos()`/`get_joints_pos_vel()` 是否会在 C 层无限阻塞？`hand.core.log_controller` 或底层串口/CAN 句柄是否存在跨实例全局状态（决定是否需要每手独立子进程隔离）？
6. **高频流式控制表现**：在 50–100 Hz 持续调用 `move_joints_pos(..., use_broadcast=True)` 时，串口/SLCAN 队列是否堆积？`config_pos_lpf_lv` 推荐档位与 `speed` 参数的实际含义是什么？
7. **触觉传感器挂载状态**：SDK 内含 `hand/sensor/tactile_sensor` 与 `vector_surface.md`（独立串口、每行 12 浮点 `(4, 3)` 矢量力帧），须确认手头左右手硬件是否实际选配该触觉硬件及独立串口。

---

### 1.2 左右手 URDF 深度审计（`03.URDF/gaiahand20_{left,right}`）

原始文件校验和：
- `gaiahand20_left.urdf`：`b76b836dbb8f42e1e0e6aea2096f4d717025bf9a310e1295d8169211c4438a73`
- `gaiahand20_right.urdf`：`c9703ba0fc7b6e9fdc18353f267f1e7754bf45d1450d7d74a4bea15095525541`

#### 完整 20 关节拓扑对比（经正向运动学解析 `base_link` 系转轴与原点）

| 序号 | 规范关节名（Canonical） | URDF 属性 | 左手限位 `[lower, upper]` (rad) | 右手限位 `[lower, upper]` (rad) | `base_link` 系转轴 | 左/右手运动语义 |
|---:|---|---|---|---|---|---|
| 0 | `thumb_joint_1` | 主动 | `[-0.7000, +0.7000]` | `[-0.6981, +0.6981]` | `[+1, 0, 0]` | 拇指自转/对掌基底 |
| 1 | `thumb_joint_2` | 主动 | `[-1.0000, +1.5000]` | `[-1.0472, +1.5708]` | `[0, 0, +1]` | 拇指 MCP 侧摆（注意右手本地 `axis=[0,0,-1]` 配 `rpy=[0,-π/2,0]`，在 `base` 系同为 `+Z`） |
| 2 | `thumb_joint_3` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, -1, 0]` | 拇指 MCP 弯曲 |
| 3 | `thumb_joint_4` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, -1, 0]` | 拇指 IP/DIP 弯曲 |
| 4 | `index_joint_1` | 主动 | **`[-0.7000, +0.3400]`** | **`[-0.6981, +0.3491]`** | `[+1, 0, 0]` | 食指 MCP 侧摆（⚠ 见下方缺陷 #2） |
| 5 | `index_joint_2` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 食指 MCP 弯曲 |
| 6 | `index_joint_3` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 食指 PIP 弯曲 |
| — | `{side}_index_joint_4` | **被动 mimic** (`index_joint_3 × 1.0`) | `[0.0000, +1.5708]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 食指 DIP 机械联动 |
| 7 | `middle_joint_1` | 主动 | `[-0.5230, +0.5230]` | `[-0.5236, +0.5236]` | `[+1, 0, 0]` | 中指 MCP 侧摆 |
| 8 | `middle_joint_2` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 中指 MCP 弯曲 |
| 9 | `middle_joint_3` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 中指 PIP 弯曲 |
| — | `{side}_middle_joint_4` | **被动 mimic** (`middle_joint_3 × 1.0`) | `[0.0000, +1.5708]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 中指 DIP 机械联动 |
| 10 | `ring_joint_1` | 主动 | **`[-0.3490, +0.6100]`** | **`[-0.3491, +0.6109]`** | `[+1, 0, 0]` | 无名指 MCP 侧摆（⚠ 见下方缺陷 #2） |
| 11 | `ring_joint_2` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 无名指 MCP 弯曲 |
| 12 | `ring_joint_3` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 无名指 PIP 弯曲 |
| — | `{side}_ring_joint_4` | **被动 mimic** (`ring_joint_3 × 1.0`) | `[0.0000, +1.5708]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 无名指 DIP 机械联动 |
| 13 | `little_joint_1` | 主动 | **`[-0.6980, 0.0000]`** | **`[0.0000, +0.6981]`** | `[+1, 0, 0]` | 小指 MCP 侧摆（左右手已镜像） |
| 14 | `little_joint_2` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 小指 MCP 弯曲 |
| 15 | `little_joint_3` | 主动 | `[0.0000, +1.5000]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 小指 PIP 弯曲 |
| — | `{side}_little_joint_4` | **被动 mimic** (`little_joint_3 × 1.0`) | `[0.0000, +1.5708]` | `[0.0000, +1.5708]` | `[0, +1, 0]` | 小指 DIP 机械联动 |

**`base_link` 坐标系定义**（`q = 0` 张手态）：
- **`+Z`**：腕部法兰指向四指指尖方向（MCP 位于 `z ≈ 0.123–0.135 m`，指尖约 `z ≈ 0.23–0.25 m`）。
- **`+X`**：掌心弯曲正方向（四指弯曲轴为 `+Y`，按右手定则正向旋转 `+θ` 使 `+Z` 指骨向 `+X` 弯曲；拇指亦位于 `+X` 侧伸展至 `x ≈ +0.074–0.077 m`）。
- **`Y`**：横向；**左手**拇指/食指在 **`-Y`**（`-0.032 / -0.036 m`）、小指在 **`+Y`**（`+0.038 m`）；**右手**拇指/食指在 **`+Y`**、小指在 **`-Y`**。

#### 已审计发现的 5 项 URDF 缺陷（接入前必须修复）

1. **右手 URDF 存在 9 个零惯量连杆与全零限值（阻塞 MuJoCo 仿真）**：
   - `gaiahand20_right.urdf` 中 `right_thumb_link_2` 以及四指的 `link_3`、`link_4` 共 9 个连杆因 SolidWorks 导出保留 6 位小数被截断为 `ixx="0.000000" iyy="0.000000" izz="0.000000"`；全部 20 个关节的 `effort="0" velocity="0"`。
   - **修法**：同目录 `gaiahand20_right.csv` 保留了科学计数法真实惯量（如 `right_index_link_3`：`ixx=1.556e-7, iyy=3.365e-7, izz=2.966e-7`），用脚本从 CSV 回填惯量并补齐合理的 `effort`/`velocity`（参照左手主动关节 `effort=2, velocity=2` 或厂商实测值）。
2. **左右手侧摆限位镜像不一致（阻塞直接映射）**：
   - 左右手 5 个侧摆轴（`joint_1`）在 `base_link` 下均为 `[+1, 0, 0]`，左右手沿 XZ 平面镜像后，向手外侧张开的旋转方向相反。
   - 对比发现：`little_joint_1` 做了取反（左 `[-0.698, 0]` vs 右 `[0, +0.6981]`），但 `index_joint_1`（左 `[-0.70, +0.34]` vs 右 `[-0.6981, +0.3491]`）与 `ring_joint_1`（左 `[-0.349, +0.610]` vs 右 `[-0.3491, +0.6109]`）**未镜像**！
   - **修法**：严禁按 URDF 猜测左右手符号；M1 必须对左右手分别调用 SDK `hand.get_joint_limits()` 并做单关节小幅度（±5°）物理测试，确认每个 `joint_1` 的真实正方向与限位后再锁定 `urdf_joint_signs` 与 URDF 限位。
3. **左右手 URDF 来自不同 CAD 版本（质量与尺寸有微差）**：
   - 左手导出自去电机外壳装配（`left_base_link` 0.111 kg，四指 `link_1→link_2` 偏置 `x=0.0105 m`，`thumb_link_3→4` `0.0437 m`）；右手导出自含 13 mm 电机模组版本（`right_base_link` 0.256 kg，`x=0.014 m`，`thumb_link_3→4` `0.0465 m`）。
   - **修法**：确认实物左右手是否为对称几何，并在 `PROVENANCE.json` 记录左右模型差异；若用于物理动力学抓取仿真，建议从统一 CAD/STEP 导出或核对质量分布。
4. **缺少显式指尖连杆（影响 DexPilot 重定向精度）**：
   - 当前末端连杆 `{side}_*_link_4` 原点位于 DIP 关节轴而非指尖表面（约差 20–25 mm）。
   - **修法**：在 MORLA 描述包中通过脚本派生修复版 URDF，为 5 根手指追加固定关节与虚拟指尖连杆 `{side}_{thumb,index,middle,ring,little}_tip_link`（位姿按 STL 沿 `+X` 包围盒端面测得并在 RViz/MuJoCo 中目视校验）。
5. **原包为 ROS 1 `catkin` 格式**：
   - `package.xml` 为 format 2 且 `mesh filename` 指向 `package://gaiahand20_{side}/...`。须转为 ROS 2 `ament_cmake` 包，并统一 `package://gaiahand_description/...` 路径。

---

## 2. MORLA 架构映射与包边界设计

严格遵循 [设备接入指南 §1.3 & §4.1](../device_integration_guide.md) 与 [插件声明驱动规范](PLUGIN_DRIVEN_PORTING.md)：**按能力拆分独立包，零公共层品牌分支，不与任何机械臂耦合**。

### 2.1 推荐包结构（`src/robots/stellarobot/`）

```text
src/robots/stellarobot/
├── gaiahand_description/                      # 独立 ROS 2 描述包（ament_cmake）
│   ├── CMakeLists.txt                         # 安装 urdf/meshes/mjcf/models.json，注册 morla_models
│   ├── package.xml                            # format=3, ament_cmake
│   ├── models.json                            # 声明 gaiahand20_{left,right} URDF/MJCF 及 sha256
│   ├── PROVENANCE.json                        # 原始 URDF/STL/STEP 来源、许可与修复脚本记录
│   ├── meshes/
│   │   ├── gaiahand20_left/*.STL              # 21 个左手 STL
│   │   └── gaiahand20_right/*.STL             # 21 个右手 STL
│   ├── urdf/
│   │   ├── gaiahand20_left.urdf               # 修复后 ROS 2 URDF（含 5 个 *_tip_link）
│   │   └── gaiahand20_right.urdf              # 修复零惯量/限值/包路径后的 ROS 2 URDF
│   ├── mjcf/
│   │   ├── gaiahand20_left.xml                # M5 MuJoCo 模型（含 4 个 equality mimic）
│   │   └── gaiahand20_right.xml
│   ├── scripts/
│   │   ├── patch_gaiahand_urdf.py             # 可复现地从原厂 URDF+CSV 生成修复版 URDF
│   │   └── make_gaiahand_mjcf.py              # 生成并校验左右手 MJCF
│   └── test/
│       └── test_gaiahand_description.py       # 检查非零惯量、限位、FK、模型目录发现
│
└── morla_gaiahand_driver/                     # 独立 ROS 2 驱动 + 组合组件包（ament_python）
    ├── package.xml                            # format=3, ament_python（不硬依赖 handsdk 以免发现/离线测试失败）
    ├── setup.py / setup.cfg
    ├── PROVENANCE.json                        # handsdk wheel 版本、平台、SHA-256、MIT 许可与安装命令
    ├── README.md                              # 安装、udev 规则、串口/SLCAN 配置、安全边界与实测证据
    ├── controller_entry_points.json           # 源码态回退索引（morla.controllers / morla.controller_dependencies）
    ├── resource/
    │   ├── morla_gaiahand_driver
    │   └── morla_components_index/
    │       └── morla_gaiahand_driver          # 内容：share/morla_gaiahand_driver/config/descriptors.json
    ├── config/
    │   ├── descriptors.json                   # 静态声明：morla.stellarobot.gaiahand20 + morla.stellarobot.gaiahand20.retarget
    │   ├── gaiahand20_left_dexpilot.yml       # 左手 DexPilot 配置
    │   ├── gaiahand20_right_dexpilot.yml      # 右手 DexPilot 配置
    │   ├── assembly.dual.fake.yaml            # 离线双手机假后端装配（兼作 Web 预设）
    │   ├── assembly.dual.quest.fake.yaml      # Quest 双手 21 点 → 双 GaiaHand 装配
    │   └── deployment.dual.real.example.yaml  # 脱敏真机部署模板（/dev/serial/by-id/... 占位符）
    ├── launch/
    │   └── gaiahand_driver.launch.py          # 复用 morla_runtime.joint_state_runtime_node 的独立 ROS 入口
    ├── morla_gaiahand_driver/
    │   ├── __init__.py                        # 严禁在顶层 import hand！
    │   ├── constants.py                       # 16 规范关节顺序、左右手默认限位、SDK 映射表
    │   ├── transport.py                       # 封装 handsdk（单手 serial/SLCAN、超时与状态校验）
    │   ├── worker.py                          # 可选子进程隔离 worker（若 M1 发现 Cython 阻塞或全局状态冲突）
    │   ├── adapter.py                         # GaiaHandAdapter（继承 CachedActuatorAdapter 或对接 worker）+ create_adapter
    │   ├── retargeting.py                     # GaiaHandRetargetController + create_controller + preflight
    │   └── node.py                            # 独立 ROS 2 节点入口（复用公共 runtime 网关）
    └── test/
        ├── test_descriptor_and_compile.py     # 静态发现、编译、SchemaV3、ABI 与 fake 符合性
        ├── test_transport_and_safety.py       # 假 SDK 替身：乱序/NaN/超限/断流/release vs stop/禁自动归零
        └── test_retargeting.py                # 21 点重定向契约、左右手、reset、边界限幅与依赖预检
```

> **若希望支持仓库外纯 Python Wheel 独立分发**：在 `morla_gaiahand_driver` 同级加 `morla_plugin.json`（参考 [examples/external_components](../../examples/external_components/README.md)），两种发现方式可无缝并存。

### 2.2 左右手建模决策：双独立实例，不用 SDK `double` 模式

| 方案 | 做法 | 评价 |
|---|---|---|
| **推荐方案（MORLA 标准）** | 同一插件 `morla.stellarobot.gaiahand20`，通过 `parameters.side: left \| right` 实例化为 `left_hand` 与 `right_hand` 两个独立组件，各自持有一个独占 `/dev/serial/by-id/...` 资源键，各自调用 `create_hand("gaia20", side, ...)` | 支持单左手、单右手、双手以及“任意双臂 + 双 GaiaHand”自由装配；单手故障隔离；与 `morla.xhand.hand` / `morla.wuji.hand` 完全一致 |
| 不推荐 | 在一个驱动里调用 `create_hand("gaia20", "double", ...)` 暴露 32 维 | 破坏单手复用、无法独立停单手、与左右手独立绑定和机械臂独立 mount 冲突 |

### 2.3 Entry Points 注册清单（无需修改 MORLA 公共代码）

在 `morla_gaiahand_driver/setup.py` 注册以下标准入口点：

```python
entry_points={
    "morla.adapters": [
        "morla.stellarobot.gaiahand20:fake = morla_gaiahand_driver.adapter:create_adapter",
        "morla.stellarobot.gaiahand20:real = morla_gaiahand_driver.adapter:create_adapter",
    ],
    "morla.controllers": [
        "morla.stellarobot.gaiahand20.retarget = morla_gaiahand_driver.retargeting:create_controller",
    ],
    "morla.controller_dependencies": [
        "morla.stellarobot.gaiahand20.retarget = morla_gaiahand_driver.retargeting:preflight",
    ],
    "console_scripts": [
        "gaiahand_driver = morla_gaiahand_driver.node:main",
    ],
}
```

---

## 3. 核心契约：关节、坐标、端口与生命周期

### 3.1 Canonical 16 主动关节顺序与双向映射

与 `gaiahand_example.py` 的 16 元素列表顺序保持一一对应（减少索引混淆）：

```python
CANONICAL_JOINTS = (
    "thumb_joint_1", "thumb_joint_2", "thumb_joint_3", "thumb_joint_4",  # 0..3 (SDK finger 1)
    "index_joint_1", "index_joint_2", "index_joint_3",                   # 4..6 (SDK finger 2)
    "middle_joint_1", "middle_joint_2", "middle_joint_3",                # 7..9 (SDK finger 3)
    "ring_joint_1", "ring_joint_2", "ring_joint_3",                      # 10..12 (SDK finger 4)
    "little_joint_1", "little_joint_2", "little_joint_3",                # 13..15 (SDK finger 5)
)
```

- **双向转换公式**（默认 `sign=+1, offset=0.0`，M1 逐关节实测后按实际符号锁定）：
  - 读反馈：`q_canonical[i] = sign[i] * q_sdk[i] + offset[i]`，`dq_canonical[i] = sign[i] * dq_sdk[i]`
  - 写目标：`q_sdk[i] = sign[i] * (q_canonical[i] - offset[i])`（`sign[i] ∈ {+1, -1}`）
- **严格校验**：`submit(target)` 收到目标后，必须按 `target["names"]` 校验无缺失/无重复/无未知关节、单位均为 `rad`、`mode == "position"`、全部有限值、按 `joint_variants[side]` 限位裁剪或拒绝，再重排为 `CANONICAL_JOINTS` 顺序下发。**严禁假设上游永远按固定顺序传入。**
- **被动联动关节**：`{side}_{index,middle,ring,little}_joint_4` 不进入 16 维 `action` 或 `position` 控制向量（避免伪造可控自由度）；在 URDF/MJCF 运动学与仿真中通过 `mimic` / `<equality><joint>` 自动联动。

### 3.2 端口、角色与结构化遥测（`port_roles` & `sample_fields`）

| 端口名 | `direction` | `semantic` | `dim` | `unit` | 说明 |
|---|---|---|---:|---|---|
| `position` | `output` | `joint_state` | 16 | `rad` | 实测 16 主动关节角（`port_roles.feedback`） |
| `velocity` | `output` | `joint_velocity` | 16 | `rad/s` | 来自 `get_joints_pos_vel()`（键 `5`/`6`）；若实测硬件不返回有效速度，则标 `valid: false` 或不暴露，绝不补零伪造 |
| `position_target` | `input` | `joint_targets` | 16 | `rad` | 16 主动关节位置目标（`port_roles.command`） |
| `joint_target` | `input` | `joint_targets` | 16 | `rad` | 兼容别名 |
| `motor_telemetry`（可选） | `output` | `numeric` | 16 | `degC` | 声明 `sample_fields`（`temp: [16] float32 degC`、`bus_voltage: [16] float32 V`、`online: [16] bool`、`fsm_state: [16] int16`），通过 `port_roles.sensors` 独立写入 HDF5（`named_fields_v1`），**不污染策略 `state`/`action` 维度** |

> **触觉扩展预留**：若后续选配星际光年触觉传感器（`hand/sensor/tactile_sensor`，每指或单块 `(4, 3)` 矢量力），应拆分为独立 `kind: sensor` 组件或独立 `sample_fields` 端口挂载到 `capture.sensors`，按 [设备接入指南 §8.1](../device_integration_guide.md#81-通用传感器) 保留单位、基线标定摘要与逐通道有效掩码。

### 3.3 生命周期与安全边界映射（严格对齐 MORLA Runtime）

| MORLA ABI 方法 | GaiaHand 实际动作 | 强制约束 |
|---|---|---|
| `create_adapter` / `configure` | 校验参数（`side`、串口路径须为 `/dev/serial/by-id/...` 等）、启动后台 I/O 线程/子进程、调用 `create_hand` + `connect()`，开始低频只读轮询 | **禁止使能电机、禁止发送任何运动指令、禁止 `hand_zero()`** |
| `health(now_ns)` / `read(now_ns)` | 返回带锁保护的最近一次有效快照（`ready`, `sample_ns`, `source`, `measured`, `synthetic`, `values`, `ports`） | 必须非阻塞；`sample_ns` 仅在收到真实新响应且全部 16 关节有限值且 `online` 有效时更新；断流超过 500 ms 自动 `ready=False` |
| `prepare()` | 检查 `health()` 新鲜且 16 电机在线无故障；按参数下发 `config_pos_lpf_lv(device_id=255, level=smooth_level)` 与可选 `set_joint_limits` | 明确记录无运动副作用（`moves: false`）；不自动使能 |
| `activate()` | 调用 `enable_all_motors_broadcast(True)` 并重新读反馈确认电机状态就绪；清空旧待发目标，等待首条显式授权目标 | **M1 确认安全前保持只读拒动（参照 LoopHand）**；确认使能不得以“发送了指令”冒充 |
| `submit(target)` | 校验激活态、具名重排、单位、有限值、限位与单拍限步（`max_joint_step`），写入最新待发槽位（覆盖旧队列防积压），由 I/O 循环按 `rate_hz` 调 `move_joints_pos(..., use_broadcast=True)` | 公共网关不再统一校验限位与步长，**必须在 Adapter 层兜底** |
| `release()`（软暂停） | 停止接收新外部目标，但保持使能并按周期维持**最后下发目标**（参考 `CachedActuatorAdapter.release()`），避免 `disarm` 或接管交还时抓持物瞬间脱落 | 若反馈已过期或故障，自动退回硬 `stop()` |
| `stop()`（硬停/急停/重置） | 立即清待发目标并调用 `emergency_stop()`（及按 M1 实测结果决定是否跟随 `enable_all_motors_broadcast(False)`）；超时慢 RPC 可声明 `stop_wait_s` | **严禁在 `stop()` 或 `close()` 调用 `hand_zero()` 或发送全零目标！** |
| `operate("home")` | 仅在用户显式触发且已确认安全时调用 `hand_zero()`，descriptor 声明 `operations.home.moves = true` | 不作为启动/停止副作用 |
| `close()` | 停止后台线程/终止托管子进程、若曾激活则先 `stop()`、最后 `hand.close()`；退出超时则抛错，避免误释放主机资源锁 | 未激活只读连接关闭时不发控制码 |

---

## 4. 分阶段接入路线图（M0–M6）

遵循 [FR3 移植教程](FR3_PORTING_TUTORIAL.md) 的分层推进策略，每阶段均可独立交付与测试：

### M0：静态描述包、契约定义与 Fake 闭环（可在当前开发机离线完成）
1. **构建 `gaiahand_description`**：
   - 将桌面 `03.URDF/gaiahand20_{left,right}` 拷贝并编写 `scripts/patch_gaiahand_urdf.py`：
     - 从 `gaiahand20_right.csv` 恢复 9 个零惯量连杆的精确惯量，补齐右手关节 `effort`/`velocity`；
     - 统一 `package://gaiahand_description/meshes/gaiahand20_{side}/...`；
     - 为五指末端追加 `{side}_{thumb,index,middle,ring,little}_tip_link`；
     - 生成 `models.json`（含精确 `sha256`、`side`、`plugins: ["morla.stellarobot.gaiahand20@1.0.0"]`）并通过 `ament_index_register_resource(morla_models CONTENT "models.json")` 注册。
2. **构建 `morla_gaiahand_driver` 静态骨架**：
   - 编写 `config/descriptors.json`（声明 `morla.stellarobot.gaiahand20` 执行器与 `morla.stellarobot.gaiahand20.retarget` 控制器、`joint_variants` 左右手 16 关节、`web` 字段与 `field_conditions`、`web.templates` 预设）。
   - 实现 `backend == "fake"` 分支直接复用 `morla_runtime.adapters.FakeAdapter`，注册 `morla_components` 与 `morla.adapters`。
3. **M0 验收标准**：
   - 发现与编译阶段**不导入 `hand`**；
   - `python3 -m morla_runtime.cli --models --model-plugin morla.stellarobot.gaiahand20` 正确列出左右手模型且 `diagnostics: []`；
   - `python3 -m morla_core.composition.cli validate/compile config/assembly.dual.fake.yaml` 通过；
   - `python3 -m morla_core.plugins.conformance config/assembly.dual.fake.yaml --instance left_hand --exercise-fake` 与 `--instance right_hand --exercise-fake` 通过；
   - Web 页面可自动发现“GaiaHand 20”设备与预设模板，且前端零修改。

### M1：SDK 边界审计、硬件身份绑定与只读 Real 驱动（Ubuntu 22.04 x86_64 目标主机）
1. **环境与权限准备**：
   - 确认目标机架构与系统 Python（ROS 2 Humble 为 Python 3.10 / glibc 2.35），安装对应 wheel：
     ```bash
     /usr/bin/python3 -m pip install handsdk-1.1.1-cp310-cp310-manylinux_2_35_x86_64.whl
     ```
   - 配置 udev 规则固定左右手物理串口/SLCAN 路径（`/dev/serial/by-id/...`）与权限（`dialout` 组或 USB-CAN `04d8:0053` / `0471:1200` 规则），记录左右手 SN（维护工具 v1.7.7 支持 SN 设置）。**生产运行禁止依赖 `auto_detect_gaia_ports()` 盲扫，防止左右手互换！**
2. **编写离线台架审计脚本（不进 MORLA 控制环，单独留证）**：
   - 分别连接左手、右手，打印 `get_joint_limits()` 完整表并与 URDF 逐项比对；
   - 逐个关节下发 `+5°` / `-5°` 微小位移，用肉眼/视频确认 16 个关节的正方向、零位、软硬限位（**重点核查 `index_joint_1` 与 `ring_joint_1` 左右手符号**）；
   - 验证 `get_joints_pos_vel(timeout=0.05)` 的实际采样频率、位置/速度单位及拔线后返回行为；
   - 验证 `enable_all_motors_broadcast(True/False)`、`emergency_stop()` 的物理效果与耗时、以及拔线/`SIGKILL` 后的硬件状态。
3. **实现只读 `GaiaHandAdapter`（默认拒绝 `activate()`）**：
   - 若 M1 审计发现 `handsdk` 存在 C 层阻塞或全局单例干扰双实例，封装独立子进程 Worker（参考 `morla_fr3_driver`）；若线程安全且超时严格有界，可继承 `CachedActuatorAdapter`（参考 `morla_loophand_driver`）。
   - 在实测确认停止与断连策略前，保留只读安全门禁，先完成双手机真实状态读取、频率监测与 `motor_telemetry` 观测验收。

### M2：受控运动闭环与独立 ROS 2 驱动入口
1. 基于 M1 实测结果解除只读门禁（或保留限制说明），实现完整 `prepare` / `activate` / `submit` / `release` / `stop` / `operate('home')`：
   - Adapter 出口内置**单拍最大关节增量限幅**（`max_joint_step_rad`）与软限位裁剪；
   - 确认 `stop()` 与 `release()` 的实测表现（特别检查：急停后不会自动归零；重连后不会重放旧目标）。
2. 提供 `gaiahand_driver` 独立节点与 `launch/gaiahand_driver.launch.py`，复用 `morla_runtime.joint_state_runtime_node`（不造第二套命令网关）。
3. 在 ROS 2 Humble 主机完成 `colcon build --symlink-install`、普通非 symlink 安装及假 DDS 网关闭环验收。

### M3：21 点手部重定向接入（Quest 3 / 数据手套 → GaiaHand20）
1. **DexPilot 基准链路（首期推荐）**：
   - 编写 `config/gaiahand20_{left,right}_dexpilot.yml`：
     - `wrist_link_name`: `"{side}_base_link"`
     - `target_joint_names`: 16 个主动 URDF 关节名（`{side}_thumb_joint_1` … `{side}_little_joint_3`）
     - `finger_tip_link_names`: 修复版 URDF 中的 5 个虚拟指尖连杆 `["{side}_thumb_tip_link", "{side}_index_tip_link", "{side}_middle_tip_link", "{side}_ring_tip_link", "{side}_little_tip_link"]`
   - 实现 `morla_gaiahand_driver/retargeting.py`（参考 [morla_xhand_hand/retargeting.py](../../src/robots/xhand/morla_xhand_hand/morla_xhand_hand/retargeting.py)）：
     - 显式处理 Quest 3 raw Unity 21 点 → GaiaHand 手掌坐标系变换（装配绑定必须声明 `input_basis_id: unity_left_handed_v1`，控制器支持绑定级 `input_basis` 覆盖）；
     - 从 `retargeter.joint_names` 按**具名字典**提取 16 个主动关节（避免受 mimic 关节输出顺序影响），经 `_bounded()` 按限位裁剪；
     - `synchronous_reanchor = True`，`reset()` 清除滤波器/LP 状态，防止跨 epoch 跳变；
     - **严禁直接复制 XHand 专有的 `index_bend_sign=-1`、`enable_thumb_fix` 或 `legacy_xhand_pinky` 拉伸参数**。
2. **离线数学与合成输入验收**：
   - 用合成张手、握拳、五指对捏、外展序列分别测试左右手重定向，核对输出有限、在限位内、无跨指串扰，并在 RViz / MuJoCo 中目视核对指尖对齐；
   - 核对掉点（NaN/缺帧）、重连（新 epoch）、单侧输入不刷新另一侧滤波。
3. **后续神经网络重定向扩展（可选）**：
   - Descriptor 预留 `retarget_backend` 枚举（初期仅 `["dexpilot"]`），后续若基于采集数据训练 GaiaHand20 专用 GeoRT / CausalGeoRT 权重，可直接按 XHand 模式扩展后端，无需改动公共框架。

### M4：Web 工作站、多设备组合与 HDF5 数据闭环
1. **单手/双手及臂+手组合**：
   - 在 `descriptors.json` 的 `web.templates` 注册 `gaiahand-dual-fake` 与 `gaiahand-dual-quest-fake`；
   - 与机械臂（如 Nero / Astral / CR5 / FR3）组合时，**仅通过 AssemblySpec 的 `instances` + `mounts` + `bindings` 装配**（`mounts` 使用 7 元素 `[x, y, z, qx, qy, qz, qw]` 连接机械臂 `flange` 到手 `base`），绝不建联合驱动包。
2. **冻结数据契约与数采闭环**：
   - `capture.state` 选 `left_hand.position`、`right_hand.position`（按需追加 `velocity`），`capture.action` 选 `left_hand.position_target`、`right_hand.position_target`，`capture.sensors` 选 `left_hand.motor_telemetry`、`right_hand.motor_telemetry`；
   - 完成一次录制 → 校验 HDF5 / `meta.json` 维度（单手 16 / 双手 32）、名称、单位、`source` 标签、`named_fields_v1` 遥测 → 跑通 `align → validate → export → loader`。

### M5：MuJoCo 仿真接入（重点解决 4 个 Mimic 关节）
1. **生成左右手 MJCF**：
   - 编写 `gaiahand_description/scripts/make_gaiahand_mjcf.py`，由修复后的左右手 URDF 生成 `mjcf/gaiahand20_{left,right}.xml`；
   - 为 16 个主动关节添加 `<position>` 执行器，为 4 个被动远节添加 `<equality><joint joint1="{side}_{finger}_joint_4" joint2="{side}_{finger}_joint_3" polycoef="0 1 0 0 0"/></equality>`。
2. **关键框架约束与标准解法（已核对 `morla_runtime/composable_scene.py:122`）**：
   - 当前公共 [composable_scene.py](../../src/common/morla_runtime/morla_runtime/composable_scene.py#L121-L127) 校验 `len(canonical) == len(source_joints)`，要求 MJCF 子树内全部 `<joint>` 与 descriptor `joints` 严格 1:1 双射——直接放入 20 关节（16 主动 + 4 mimic）MJCF 会报 `source joint count 20 differs from contract 16`。
   - **推荐解法（最小通用公共层扩展）**：扩展 `composable_scene.py`，自动识别 `<equality><joint joint1="..."/>` 中的从动关节集合 `passive_joints`，仅对 `active_joints = [j for j in source_joints if j not in passive_joints]` 做与 `canonical` 的 1:1 双射校验和自动伺服生成，并补齐通用回归测试（零品牌分支，同时惠及所有带机械联动的灵巧手与夹爪）。
   - **备选解法**：若需要定制高保真接触/腱绳传动动力学，可在 descriptor 声明 `geometry.simulation.provider: "morla.stellarobot.gaiahand20"` 并通过 `morla.simulation_scenes` 注册独立仿真场景工厂（参考 MMK2）。
3. **M5 验收**：
   - 校验 MJCF 与 URDF 在多组随机姿态下的 FK 误差（含 4 个 mimic 远节）、多实例（左右手同场景）命名空间不冲突、与机械臂 `mount` 拼装正确，并明确标注是否覆盖碰撞与动力学标定。

### M6：实体联调、长稳与归档交付
- 按 [主机编译与硬件验收手册](../testing/host_build_and_hardware_acceptance.md) 执行真机有限动作、Quest 3 实体双手机遥操、双臂+双 GaiaHand 整机联调、数据回放与长稳测试；
- 填写 [ROBOT_PORTING_WORKSHEET.md](ROBOT_PORTING_WORKSHEET.md) 与 `docs/integrations/gaiahand20.md` 正式交付记录，逐项标明 `PASS / FAIL / NOT_RUN / BLOCKED_ENV` 与实测证据路径。

---

## 5. 关键交付件与代码配置骨架

### 5.1 描述包模型清单（`gaiahand_description/models.json`）

```json
[
  {
    "model_id": "gaiahand20_left",
    "path": "urdf/gaiahand20_left.urdf",
    "format": "urdf",
    "side": "left",
    "sha256": "REPLACE_WITH_PATCHED_LEFT_URDF_SHA256",
    "plugins": ["morla.stellarobot.gaiahand20@1.0.0"]
  },
  {
    "model_id": "gaiahand20_right",
    "path": "urdf/gaiahand20_right.urdf",
    "format": "urdf",
    "side": "right",
    "sha256": "REPLACE_WITH_PATCHED_RIGHT_URDF_SHA256",
    "plugins": ["morla.stellarobot.gaiahand20@1.0.0"]
  },
  {
    "model_id": "gaiahand20_left",
    "path": "mjcf/gaiahand20_left.xml",
    "format": "mjcf",
    "side": "left",
    "sha256": "REPLACE_WITH_LEFT_MJCF_SHA256",
    "plugins": ["morla.stellarobot.gaiahand20@1.0.0"]
  },
  {
    "model_id": "gaiahand20_right",
    "path": "mjcf/gaiahand20_right.xml",
    "format": "mjcf",
    "side": "right",
    "sha256": "REPLACE_WITH_RIGHT_MJCF_SHA256",
    "plugins": ["morla.stellarobot.gaiahand20@1.0.0"]
  }
]
```

### 5.2 静态组件与控制器描述（`morla_gaiahand_driver/config/descriptors.json` 核心片段）

```json
[
  {
    "descriptor_version": 1,
    "api_version": "1.0",
    "plugin_id": "morla.stellarobot.gaiahand20",
    "plugin_version": "1.0.0",
    "kind": "actuator",
    "ports": {
      "position": { "direction": "output", "semantic": "joint_state", "dim": 16, "unit": "rad", "codec": "numeric", "dtype": "float64" },
      "velocity": { "direction": "output", "semantic": "joint_velocity", "dim": 16, "unit": "rad/s", "codec": "numeric", "dtype": "float64" },
      "position_target": { "direction": "input", "semantic": "joint_targets", "dim": 16, "unit": "rad", "codec": "numeric", "dtype": "float64" },
      "joint_target": { "direction": "input", "semantic": "joint_targets", "dim": 16, "unit": "rad", "codec": "numeric", "dtype": "float64" },
      "motor_telemetry": {
        "direction": "output",
        "semantic": "numeric",
        "dim": 16,
        "unit": "degC",
        "codec": "numeric",
        "dtype": "float32",
        "sample_fields": {
          "temp": { "dtype": "float32", "shape": [16], "unit": "degC" },
          "bus_voltage": { "dtype": "float32", "shape": [16], "unit": "V" },
          "online": { "dtype": "bool", "shape": [16] },
          "fsm_state": { "dtype": "int16", "shape": [16] }
        }
      }
    },
    "port_roles": {
      "feedback": "position",
      "command": "position_target",
      "sensors": ["motor_telemetry"]
    },
    "command_modes": ["position"],
    "backend_variants": {
      "fake": { "available": true, "validation_level": "protocol" },
      "sim": { "available": false, "validation_level": "pending_m5_mimic_mjcf" },
      "real": {
        "available": true,
        "requires": ["handsdk (import hand)", "pyserial", "stable /dev/serial/by-id port"],
        "validation_level": "NOT_RUN_hardware_acceptance_required"
      }
    },
    "resources": {
      "session_family": "morla.stellarobot.gaiahand20",
      "sharing": "exclusive",
      "stop_policy": "emergency_stop_unverified"
    },
    "operations": {
      "prepare": { "moves": false },
      "enable": { "moves": false },
      "stop": { "moves": false },
      "home": { "moves": true, "scope": "component" }
    },
    "geometry": {
      "frames": ["base", "flange", "mount"],
      "calibration_required": true,
      "collision_verified": false,
      "kinematics": { "package": "gaiahand_description", "path": "urdf/gaiahand20_{side}.urdf" }
    },
    "joint_variants": {
      "left": [ "...16 active joints with urdf_name=left_* and M1-verified limits..." ],
      "right": [ "...16 active joints with urdf_name=right_* and M1-verified limits..." ]
    },
    "configuration_schema": {
      "type": "object",
      "additionalProperties": false,
      "properties": {
        "side": { "type": "string", "enum": ["left", "right"] },
        "connection_mode": { "type": "string", "enum": ["serial", "slcan"] },
        "port": { "type": "string" },
        "baudrate": { "type": "integer", "enum": [230400, 500000, 921600] },
        "has_main_board": { "type": "boolean" },
        "slcan_tty_baudrate": { "type": "integer", "minimum": 9600 },
        "slcan_arbitration_bitrate": { "type": "integer", "minimum": 125000 },
        "slcan_data_bitrate": { "type": "integer", "minimum": 500000 },
        "smooth_level": { "type": "integer", "minimum": 0, "maximum": 5 },
        "move_speed": { "type": "number", "exclusiveMinimum": 0, "maximum": 2.0 },
        "rate_hz": { "type": "number", "minimum": 1, "maximum": 100 },
        "max_joint_step_rad": { "type": "number", "exclusiveMinimum": 0, "maximum": 0.5 },
        "max_sample_age_ms": { "type": "number", "exclusiveMinimum": 0 },
        "initial_positions": { "type": "array", "items": { "type": "number" }, "minItems": 16, "maxItems": 16 },
        "retarget_backend": { "type": "string", "enum": ["dexpilot"] }
      }
    },
    "defaults": {
      "side": "right",
      "connection_mode": "serial",
      "baudrate": 921600,
      "has_main_board": true,
      "smooth_level": 3,
      "move_speed": 0.8,
      "rate_hz": 50,
      "max_joint_step_rad": 0.15,
      "retarget_backend": "dexpilot"
    },
    "web": {
      "label": "GaiaHand 20 灵巧手",
      "connection_fields": ["connection_mode", "port", "baudrate", "has_main_board", "slcan_tty_baudrate", "slcan_arbitration_bitrate", "slcan_data_bitrate"],
      "field_backends": { "initial_positions": ["fake", "sim"] },
      "field_conditions": {
        "baudrate": { "connection_mode": ["serial"] },
        "slcan_tty_baudrate": { "connection_mode": ["slcan"] },
        "slcan_arbitration_bitrate": { "connection_mode": ["slcan"] },
        "slcan_data_bitrate": { "connection_mode": ["slcan"] }
      },
      "preferred_controllers": { "hand_landmarks": "morla.stellarobot.gaiahand20.retarget" },
      "templates": [
        { "id": "gaiahand-dual-fake", "title": "GaiaHand 20 双手（Fake）", "package": "morla_gaiahand_driver", "path": "config/assembly.dual.quest.fake.yaml" }
      ]
    }
  },
  {
    "descriptor_version": 1,
    "api_version": "1.0",
    "plugin_id": "morla.stellarobot.gaiahand20.retarget",
    "plugin_version": "1.0.0",
    "kind": "controller",
    "ports": {},
    "controller_types": {
      "inputs": ["hand_landmarks"],
      "outputs": ["joint_targets"],
      "target_plugins": ["morla.stellarobot.gaiahand20"]
    },
    "backend_variants": { "fake": { "available": true }, "sim": { "available": true }, "real": { "available": true } },
    "web": { "label": "GaiaHand 20 手势重定向" }
  }
]
```

> 注：M5 完成 `composable_scene.py` 被动 mimic 关节支持并验证左右手 MJCF 后，再将 `backend_variants.sim.available` 改为 `true` 并在 `geometry` 增加 `simulation: {"package": "gaiahand_description", "path": "mjcf/gaiahand20_{side}.xml", "root_body": "{side}_base_link", "flange_body": "{side}_base_link"}`。

### 5.3 双手装配与真机部署模板

**`config/assembly.dual.quest.fake.yaml`**（离线验证与 Web 预设）：

```yaml
assembly_version: 1
assembly_id: gaiahand20_dual_quest
revision: 1
instances:
  quest:
    plugin: morla.input.quest
    version: '1.0.0'
    backend: fake
    parameters:
      side: both
  left_hand:
    plugin: morla.stellarobot.gaiahand20
    version: '1.0.0'
    backend: fake
    parameters:
      side: left
  right_hand:
    plugin: morla.stellarobot.gaiahand20
    version: '1.0.0'
    backend: fake
    parameters:
      side: right
bindings:
  - id: quest_left_hand
    source: quest.left_landmarks
    target: left_hand.position_target
    controller: morla.stellarobot.gaiahand20.retarget
    deadman: quest.left_hold
    input_basis_id: unity_left_handed_v1
  - id: quest_right_hand
    source: quest.right_landmarks
    target: right_hand.position_target
    controller: morla.stellarobot.gaiahand20.retarget
    deadman: quest.right_hold
    input_basis_id: unity_left_handed_v1
capture:
  state: [left_hand.position, right_hand.position]
  action: [left_hand.position_target, right_hand.position_target]
  sensors: [left_hand.motor_telemetry, right_hand.motor_telemetry]
  dataset_fps: 30
  action_source: command
  hold_frames: 0
  max_gap_ms: 100
```

**`config/deployment.dual.real.example.yaml`**（禁止直接启动占位符）：

```yaml
deployment_version: 1
deployment_id: gaiahand20_bench_a
instances:
  quest:
    backend: real
    device_id: quest3_headset_01
    resource_key: net:quest3:bench_a
  left_hand:
    backend: real
    device_id: REPLACE_WITH_LEFT_BY_ID_BASENAME
    resource_key: serial:REPLACE_WITH_LEFT_BY_ID_BASENAME
    resources: ['serial:REPLACE_WITH_LEFT_BY_ID_BASENAME']
    parameters:
      connection_mode: serial
      port: /dev/serial/by-id/REPLACE_WITH_LEFT_HAND_PORT
      baudrate: 921600
      has_main_board: true
      smooth_level: 3
    verified: false
    stop_verified: false
  right_hand:
    backend: real
    device_id: REPLACE_WITH_RIGHT_BY_ID_BASENAME
    resource_key: serial:REPLACE_WITH_RIGHT_BY_ID_BASENAME
    resources: ['serial:REPLACE_WITH_RIGHT_BY_ID_BASENAME']
    parameters:
      connection_mode: serial
      port: /dev/serial/by-id/REPLACE_WITH_RIGHT_HAND_PORT
      baudrate: 921600
      has_main_board: true
      smooth_level: 3
    verified: false
    stop_verified: false
calibrations: {}
metadata:
  acceptance_record: REPLACE_WITH_EVIDENCE_REFERENCE
```

---

## 6. 必测反例与验收矩阵

按 [设备接入指南 §11.2](../device_integration_guide.md#112-必测反例) 逐项留证（状态仅填 `PASS / FAIL / NOT_RUN / BLOCKED_ENV`）：

| 类别 | 必测反例 | 预期行为 |
|---|---|---|
| 发现与依赖 | 未安装 `handsdk` 的环境运行 `default_catalog()` 与 `compile_system()` | 正常发现和编译，**不触发 `import hand`**；`preflight()` 明确报缺 `hand` |
| 物理资源隔离 | `left_hand` 与 `right_hand` 误填同一串口 `resource_key` | 编译阶段 `RESOURCE_CONFLICT` 直接拒绝 |
| 输入契约 | `submit` 传入乱序关节名、缺关节、错误单位 `deg`、`NaN/Inf`、超限或单拍巨幅跳变 | 拒绝非法包，合法包严格按 canonical 重排并受 `max_joint_step_rad` 限幅 |
| 反馈新鲜度 | 拔掉单手串口或单电机离线 | 超过 `max_age_ms` 后 `health().ready` 变 `False`、`online` 掩码标记故障，绝不刷新旧缓存时间伪装正常 |
| 停止与软暂停 | 激活运动中执行 `disarm`（`release()`）与 `estop`/`stop`（`stop()`） | `release()` 保持最后目标不掉电；`stop()` 立即触发急停/失能且**不自动发 `hand_zero()`** |
| 重连与重置 | 急停锁存期提交命令；`reset` 后未重新 `activate` 提交命令；断开重连 | 锁存/未激活一律拒绝；重连后不重放旧目标 |
| 重定向 | 缺关键点、含 `NaN`、20 点输入、松开 `hold` 后再按、切换 input epoch | 拒绝畸形骨架；松开/切 epoch 时 `reset()` 清滤波状态；左右手互不污染 |
| 数据落盘 | 录制 32 维双手机 + `motor_telemetry`（`named_fields_v1`），再断开单手 | 正常帧 HDF5 维度/字段/单位/时间戳与 `SchemaV3` 严丝合缝；断流期间不写伪造数据 |
| 硬件与平台 | 核对 Ubuntu 22.04 x86_64 与目标主机（若有 Jetson ARM64 则单独核对 `v1.1.1` wheel）；单手/双手逐关节小幅运动与 8 小时稳定性 | 仅以目标机实测日志、波形和视频作为 `PASS` 依据 |
