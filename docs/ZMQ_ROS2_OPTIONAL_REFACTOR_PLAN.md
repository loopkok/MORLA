# MORLA 通信重构计划 · ZeroMQ 与可选 ROS 2

[交付标准](#1-交付标准) · [改造边界](#2-现状与改造边界) · [目标架构](#3-目标架构与运行方式) · [通信协议](#4-通信协议与控制约束) · [实施清单](#5-分阶段实施清单) · [回归矩阵](#6-现有功能回归矩阵) · [验收与 CI](#7-验收与持续集成) · [回退操作](#8-发布与回退操作)

**状态**　待实施。本文定义交付顺序和验收条件。下文带“拟新增”的模块、配置、命令与测试目前不能直接使用。

**代码基线**　调研从 `18122ee` 开始。双手实验、Web 工作站更新与配套文档已纳入 `0f755a8`，实际迁移基线在 Z0 冻结。

**目标**　新部署可以在独立 Conda 环境中安装 MORLA、启动 Web 或无界面会话、接收输入、仿真、控制已验收设备、采集数据、推理与回放。独立进程之间默认使用 ZeroMQ + MessagePack。ROS 2 Humble 继续支持既有用户、设备和工具，可按需安装。

## 1. 交付标准

将“已有功能都能正常使用”落实到三个独立的验收结果。

| 交付项 | 必须证明 | 未通过时的处理 |
|---|---|---|
| 现有部署兼容 | 同一配置、原有命令、ROS 话题与服务、Web 操作、数据和设备行为，在升级后的兼容环境中逐项复测 | 拦截影响该功能的变更，继续提供上一个已验收版本 |
| 独立部署可用 | 新建 Conda 环境，不安装 ROS、ament、colcon，不依赖源码目录，能运行声明支持的完整流程 | 该功能标记为缺失或仍需桥接，不能算作独立运行通过 |
| 迁移结果等价 | 同一输入与装配，两条路径的控制意图、坐标、时序、控制权、记录结果、异常行为满足第 7 节的判据 | 保留原路径作为默认，修复后用同一数据重测 |

**切换单位为具体工作流**，例如“Quest 双手 → Nero 双臂 + XHand → 三路相机录制”。单个驱动通过不代表组合通过。任何原本可用的流程都必须有可执行的保留路径。只读设备继续只读，尚未完成现场验收的能力单列。跳过、环境缺失和历史通过记录都不能代替本轮验收。

**首个里程碑**　在没有 ROS 的干净机器上，用录制的 Quest 流驱动双臂 MuJoCo，Web 与无界面各跑一次，完成暂停、重新跟随、录制、导出、回放与停止。并行保留 Humble 原入口。先在这个闭环验证 ZeroMQ 和数据一致性，再迁移真机。

## 2. 现状与改造边界

| 位置 | 当前行为 | 计划 |
|---|---|---|
| [编译器](../src/common/morla_core/morla_core/composition/compiler.py)、[资源定位](../src/common/morla_core/morla_core/resource_locator.py)、[模型目录](../src/common/morla_core/morla_core/plugins/models.py) | 组合编译已独立，部分内置描述和模型依靠 ament 索引或源码回退 | 补齐 wheel 内资源发现、完整性检查和安装后测试，兼容原索引 |
| [运行时](../src/common/morla_runtime/morla_runtime/session.py)、[ROS 网关](../src/common/morla_runtime/morla_runtime/ros_bridge.py) | RuntimeSession 可直接嵌入。ROS 网关构造会话，公开命令、回执、状态、健康和两类服务 | 共享同一个会话宿主，新增 ZMQ 网关。网关只转换协议，控制权归运行时 |
| [ControlHost](../src/common/morla_teleop/morla_teleop/session.py)、[BindingEngine](../src/common/morla_teleop/morla_teleop/engine.py) | 绑定引擎可复用，ControlHost.connect 已有 manager_factory，默认选 ROS | 统一选择输入管理器，保留现有控制器、滤波、IK 和重定向 |
| [输入进程](../src/common/morla_input/morla_input/processes.py)、[ROS 输入管理器](../src/common/morla_input/morla_input/ros_sources.py) | Quest、手柄等由 ROS 节点采集，真实输入预检也会检查 rclpy | 依据所选输入实现预检。直接接收或由独立进程向 ZMQ 发送，兼容原话题 |
| [组合 Web](../src/common/morla_web_manager/morla_web_manager/composable_service.py)、[会话启动器](../src/common/morla_web_manager/morla_web_manager/session_cli.py) | Web 的 connect_inputs 直接实例化 RosInputManager。会话启动器主动调用它，即使没有输入也可能加载 ROS | Web、CLI、ROS 入口共用后端选择与清理逻辑。无输入时不创建接收节点 |
| [原生设备桥](../src/robots/native/morla_native_bridge/morla_native_bridge/native_ros.py)、[插件选择](../src/common/morla_runtime/morla_runtime/plugins.py) | Nero、Astral、XHand、Wuji 的 real 工厂会启动 ROS 驱动。多个同名工厂会被拒绝 | 按物理设备选实现，保留现有桥，逐个增加 SDK 或独立驱动进程 |
| [组合采集器](../src/common/morla_data_collect/morla_data_collect/composable_recorder.py)、[策略客户端](../src/common/morla_policy_inference/morla_policy_inference/client.py) | 已有独立录制路径和 WebSocket 策略协议 | 复用原路径。验证输入、反馈和动作语义，保持历史数据兼容 |
| [原 Web 服务](../src/common/morla_web_manager/morla_web_manager/web_server.py)、[旧启动栈](../src/common/morla_bringup/morla_bringup/robot_profile_launch.py) | Profile、ROS 监控、钢琴和部分运维脚本仍走旧栈 | 先保留完整 Humble 环境，再按工作流移植可独立部分。显式列出仍需 ROS 的入口 |

调研时在本机 Anaconda Python 3.13.5、无 rclpy、有部分已装 MORLA 包和 ament_index_python 的环境，使用源码路径运行了 127 项测试。屏蔽主要 ROS 模块后复跑其中 36 项通过。这里没有验证全新安装、ROS 真正收发、真实硬件或目标 Linux 主机性能。Z0 要重新采集基线。

## 3. 目标架构与运行方式

```text
浏览器 / 移动端 ── HTTP + WebSocket ──┐
无界面 CLI / SDK ── 进程内调用 ────────┤
外部 MORLA 客户端 ── ZMQ ──────────────┤
可选 ROS 2 网关 ── 话题 / 服务转换 ─────┤
                                       ▼
                    一个会话宿主，统一仲裁和生命周期
  输入管理器 → InputFrame → BindingEngine → RuntimeSession → 设备适配器
     ↑                           ↑               │             ├─ 本地 SDK / Pipe
  Quest TCP/UDP、手柄、手套       策略 / 回放      │             ├─ ZMQ 驱动进程
  或独立 ZMQ 输入进程             人工接管         │             └─ 可选 ROS 设备桥
                                                 ↓
                                 采集回调 / 诊断 / 状态与预览
```

### 3.1 三种部署方式

| 模式 | 运行环境和入口 | 资源归属 |
|---|---|---|
| 独立模式 | Conda 运行 `morla-composable-web`、`morla-composable-session` 或 `morla-runtime`。本地直连，独立客户端走 ZMQ IPC | 一个 RuntimeSession 拥有控制权、设备锁和驱动进程。只在需要跨进程时启动网关 |
| 混合模式 | Conda 宿主通过本机 IPC 调用系统 Python 中的独立 ROS 设备桥，或由 ROS 网关向外提供原话题和服务 | 桥只代理已分配的设备或接口，不新建第二个运行时。此模式仍需安装 ROS |
| 兼容模式 | 保留原 `ros2 launch`、`ros2 run`、Profile、Web v1、钢琴和运维脚本。使用系统 Python + Humble | 保留原有进程归属、锁及启动参数。禁止同一设备同时由兼容模式和新宿主控制 |

在同一宿主中，Web 和 ZMQ 共用控制权仲裁、输入管理器、策略服务、录制器和操作状态表。独立客户端只附着到已存在的会话，不因重连启动新会话。原 CLI 只负责启动和预检的行为保留，启用外部控制需要显式参数。不得因加载配置、启动网关或订阅成功而隐式激活。

### 3.2 配置分离与旧版本兼容

**拟新增**独立运行配置 `runtime.yaml`。先通过新入口的 `--runtime-config` 或宿主配置文件加载，避免修改现有 AssemblySpec、DeploymentSpec 和保存的 revision。下例用于说明配置结构，在 Z1 固化 schema。

```yaml
runtime_version: 1
mode: standalone
gateway:
  transport: zmq
  endpoint: ipc
  access: read_only
  protocol_version: 1
inputs:
  quest_pair: {provider: direct}
devices:
  arm_board: {provider: sdk}
```

- `inputs` 引用已编译的 input instance_id，`devices` 引用 device_sessions 中的物理 session_id。上例名称是占位符。解析时拒绝未知 ID、共享板不同实现、重复键、相互冲突的启动参数和版本不匹配。
- `fake / sim / real` 表示执行环境，`direct / sdk / zmq / ros2` 表示可选择的输入或驱动实现。网关传输方式单独配置。更换传输不得把 real 改成 fake，不得更换模型、关节语义或设备身份。
- 旧入口未声明配置时保持原默认行为。新入口选择独立部署，外部网关默认关闭，显式启用后默认只读。新安装模板在 Z8 按已验收清单选择 ZMQ。不得根据本机碰巧安装了哪个包自动改变控制路径。
- 解析一次后固定该会话的实现、协议版本、端点和分发包版本。预检、启动和 Web 展示使用同一结果。缺依赖明确报告实例、缺失项和允许的安装方式，禁止静默回退到 ROS、另一个设备或模拟数据。
- 保留原 `assembly_hash`、`deployment_hash`、`geometry_hash`、`input_mapping_hash`、`feature_contract_hash` 语义。通信配置和实现清单单独记录摘要，预览与启动之间发生改变需重新确认配置。旧快照只读校验，确因描述或编译器升级需要重编时，展示差异并另存新 revision，保留原文件和环境供回退。
- Web 只选择服务端登记的连接配置，不能通过装配、HTTP 或消息注入命令行、Python 导入路径、文件路径或任意远端地址。令牌、口令和密钥不进入装配、录制文件或可下载日志。

### 3.3 组件与安装

1. **拟新增 `morla_transport_zmq`**，集中实现 PyZMQ、MessagePack 编解码、客户端、网关、超时、连接状态和统计。保持 `morla_core` 与 `morla_runtime` 的基础导入无需 ROS、PyZMQ、厂商 SDK、Torch 或 MuJoCo。协议数据结构放在 `morla_core.contracts`。
2. 复用 `morla.adapters`、`morla.processes`、`morla.ros_inputs`、`morla.kinematics` 和 `morla.simulation_scenes`。增加可区分 provider 的输入和设备注册，先匹配显式选择，再兼容旧工厂。禁止新的 SDK 工厂与现有桥重复注册同一 `plugin_id:real`。第三方插件仍校验所属 distribution。
3. 将 Nero/Astral 的运动学注册与必须安装原生桥的条件解开。将组件描述、`models.json`、URDF/MJCF、网格、标定模板、Web dist、静态页及双手工具按包安装。专测仅安装 wheel 且工作目录在源码树外的资源定位，保留 `package://robot_description` 的历史解析。
4. 提供 Conda 环境文件、锁定的依赖清单和 wheel 构建入口，分核心、传输、Web、仿真、采集、学习客户端、设备 SDK 和开发测试。对齐现有 Python 3.10/3.12 测试矩阵，首选 3.12 作为独立参考环境。3.13 和其他版本按实际依赖另验。厂商二进制仅支持指定 ABI 时，隔离于专用驱动进程。
5. 保留 [现有构建脚本](../scripts/build.sh)、package.xml、ament、CMake、消息生成和 colcon 两种安装布局。混合模式用受控启动器为子进程设置 Humble 环境，避免 Conda 和 ROS 的 Python、动态库搜索路径互相污染。

## 4. 通信协议与控制约束

### 4.1 协议 v1 草案

以 [Python 命令契约](../src/common/morla_core/morla_core/contracts/commands.py)、[InputFrame](../src/common/morla_input/morla_input/adapters/normalized.py) 和 [ROS 接口](../src/common/morla_interfaces) 为对照。新协议独立版本化。保持原 ROS 消息包可编译，禁止为了新字段直接破坏已有 ROS 类型。

| 数据或操作 | 拟用通道 | 必须保留的语义 |
|---|---|---|
| 会话状态、ComponentHealth、关节、基座速度、里程计 | PUB/SUB 广播 + 独立状态查询 | 订阅后先取快照，用版本或序号衔接增量，发现缺口重新查询。保留新鲜度、单位、坐标系和测量来源 |
| Quest 姿态、手部骨架、手柄轴、标准输入 | 直接回调或 ZMQ 最新值流 | 按来源、侧别及端口保留最新有效样本。每个字段保留原时间，不能用按钮更新刷新旧姿态 |
| 握持释放、按键边沿、踏板、语音、录制操作 | 事件请求与确认 | 事件 ID 去重，确认丢失可查询。持续握持还须有新鲜电平，超时失效。不能仅依靠某个 release 包到达 |
| CommandEnvelope、ComponentTarget、CommandReceipt | 独立 DEALER/ROUTER 异步通道 | 批内所有目标先校验，按组派发并关联回执。连续位置目标允许过期淘汰，轨迹段和相对增量不得套用覆盖规则 |
| RuntimeOperation、ControlAuthority | 独立 DEALER/ROUTER 请求通道 | 支持 acquire、renew、revoke、prepare、activate、home、workpos、disable、disarm、stop、estop、reset、status、cancel，保持现有操作结果及异步查询 |
| 预览、压缩图、深度、触觉等大样本 | 独立媒体通道或本机共享内存 | 小头部加二进制负载，校验编码、维度、步长、大小和帧号。预览允许丢帧，录制缺口要显式报告 |
| 原始数据集和策略服务 | 直接采集回调，沿用原策略 WebSocket | 录制器不依赖预览或可丢帧的广播。保留 OpenPI/ACT 已有 ndarray 编码、模型握手、超时与错误返回 |

**消息字段约定**

- 公共头含 `version`、`kind`、`session_id`、`stream_id`、`sequence` 和时钟域，负载按种类校验。建立连接先查询协议版本、实例、能力、最大帧长及会话标识。版本不兼容时拒绝写入。保留固定二进制样例作为跨版本测试。
- 输入保留 `source_id`、`source_epoch`、`source_time_ns`、`received_ns`、`frame_id`、`input_basis_id`、`ports`、`port_metadata`、`valid` 与 `synthetic`。Python 的 `source_epoch` 是字符串，ROS InputEnvelope 是 uint64。桥按会话建立可追踪映射，不截断、不隐式转整数。Quest v3 的 epoch、generation 和左右手序号另行保留。
- 命令沿用 `producer/token/epoch/sequence/issued_ns/ttl_ns/commands`，目标保留 `component_id/mode/names/values/units`。回执关联会话、控制权代次、序号和命令 ID，记录被拒原因、实际派发组件、时间和可用的设备确认。没有实测完成证据时只报告已派发。
- 有副作用的操作使用 `session_id + 已认证调用者 + request_id` 去重，校验操作名、组件和参数摘要。相同请求返回原结果，同 ID 不同内容报冲突。查询与取消引用原操作。缓存有界，超出保留期或重启后无法确认时返回结果未知，禁止重发使能、回零和运动命令。记录最终状态后再关闭操作查询窗口。
- 采用 MessagePack 基础类型和有界二进制块。拒绝重复键、未知必填版本、非有限值、非法嵌套、过长数组及超限帧。禁止 pickle 和任意对象反序列化。数值 dtype、字节序和维度由协议声明。原策略协议独立保持兼容。

**端点与负载隔离**

- 同机默认 `ipc://`，目录由宿主按用户与会话创建，限制目录及套接字访问权。只清理由本进程创建且确认无存活所有者的端点。启动前检查路径长度和冲突。每个 socket 由固定 I/O 线程或事件循环持有，用有界邮箱把结果交给控制线程。
- 操作、命令、遥测、图像分开设队列上限、发送超时、关闭时限和溢出计数。复用 [LatestMailbox](../src/common/morla_runtime/morla_runtime/adapters.py) 处理可覆盖的值，不能只靠 HWM 保证最新。慢订阅者、磁盘或图像编码不得堵塞控制线程。紧急停止请求有独立优先处理能力，不排在推理、回零或视频队列之后。
- 只读订阅者不能申请控制权。会话租约不能代替调用方认证。首版写入限受信任本机进程，端点清单、身份与权限按部署固定。TCP 默认关闭。跨机启用前另验双向身份、加密、授权、重连和时钟误差，未通过时保留现有远程策略协议。传输行为依据 [libzmq 套接字说明](https://libzmq.readthedocs.io/en/latest/zmq_socket.html) 核对。

### 4.2 开放外部写入之前必须解决的问题

当前 [独立运行时测试](../src/common/morla_runtime/test/test_runtime.py) 明确覆盖了独立模式下错误权限字段、重复和过期命令以及部分非法目标仍由 fake 接受的行为。[工作站仲裁](../src/common/morla_web_manager/morla_web_manager/workstation_control.py) 另有控制权检查。直接把现有 `submit()` 暴露到 ZMQ 会绕开部分约束。

| 变更 | 落地要求与反例 |
|---|---|
| 单一仲裁入口 | Web、无界面、ZMQ、ROS、策略与回放最终都进入同一会话校验。工作站的暂停、交接中冻结、浏览器按住控制等附加约束继续生效。多个入口不得各发一份租约 |
| 补齐现有调用者 | 先盘点所有 submit、acquire、renew、switch 和 revoke 调用。ControlHost 当前构造的人工命令缺 token、epoch 和 ttl_ns。迁移其授权和续租，补齐旧客户端适配及测试，再启用严格校验。外部命令不能由网关代填缺失权限 |
| 权限与时间 | 仅在 ACTIVE、会话匹配、当前生产者及资源被授权、租约有效、序号递增、命令未过期时派发。到期后禁止续活旧租约。切换、撤销、失联或重启时注销旧代次、清空待发值。停止和撤销不能被过期运动租约阻挡 |
| 时钟与积压 | 以宿主单调时钟计算本地期限，记录源时间、入口、绑定、派发和反馈时间。跨主机不直接相减单调时钟。不能把网络积压的旧包重标为新命令。无法证明命令有效时拒绝远端写入。保留 ROS 时间、仿真时间与采集时间的分域转换 |
| 目标与部分失败 | 检查目标唯一、名称顺序、模式、单位、长度、数值及设备限位。校验失败时整批零派发。运行中部分失败时列出已发目标、执行组停止并报告各设备结果，禁止声称原子执行或自动补发 |
| 软暂停、停止与急停 | 保留 release/disarm 的设备特定语义，与 stop、急停锁存、reset 区分。重置后不自动激活。HOME/WORKPOS 的 DISPATCHED 与完成分开，迟到的 enable 回执不得恢复 ACTIVE。硬件看门狗、独立急停和停止确认逐设备验证 |
| 生命周期与互斥 | 复用 [ResourceManager](../src/common/morla_runtime/morla_runtime/resource_manager.py)、设备锁、共享会话和 [ProcessSupervisor](../src/common/morla_runtime/morla_runtime/supervisor.py)。单一物理连接只开一次。保留锁文件描述符继承与校验，不能通过换锁目录绕开旧栈。关闭结果不确定时阻止下一写入者 |
| 失败与退出 | 所有宿主统一执行冻结新命令、撤销权限、停止设备、收尾采集、关闭输入及自有子进程、关闭通道、确认后释放锁。异常时继续尝试其余清理并逐项报告。停止请求结果、设备停止确认、输入 PID 退出和宿主退出分别记录 |

**兼容性处理**　先把旧测试的现状断言归档为有版本的基线。新增拒绝用例与合法操作正例，列出需要升级的调用者和错误码变化。原部署保留可回退安装。不得通过删除失败用例、放宽超时，或给不可信客户端设置免校验开关获得通过。需要改变旧接口行为的缺陷修复单独提交并写迁移说明。

**已知项 UR11**　Web stop 会关闭输入，当前无界面 ROS stop 服务只停止执行器，输入在宿主退出时才关闭。先复现并记录两个时间点，再统一新会话宿主的关闭逻辑。对原 ROS 服务单独回归，若现场依赖原有驻留行为，保留显式兼容方式及说明。以托管进程已退出、external 进程未被误停、端口可复用、重复 stop 幂等作为新路径通过条件。

## 5. 分阶段实施清单

每一阶段按下列任务拆成可独立回退的变更。先提交测试和基线，再提交实现，最后更新该阶段证据与使用说明。公共依赖顺序为 Z0 → Z1 → Z2。Z3 和 Z4 可在只读、fake 和仿真下分别推进，Z5 写入联调必须同时通过 Z3 与 Z4。Z6 按设备交付，Z7 的兼容回归从 Z0 起持续运行。Z8 逐条批准默认切换。

| 阶段 | 核心交付 | 放行范围 |
|---|---|---|
| Z0 | 功能清单、基线包、输入与输出样本 | 能复现原功能，能回到原安装 |
| Z1 | Conda 与 wheel 安装、配置解析 | 无 ROS 离线运行，默认不对外写入 |
| Z2 | ZMQ 协议、只读网关、客户端 | 可观测，可与原状态对照 |
| Z3 | 会话宿主、统一仲裁、故障处理 | 只允许 fake 和 sim 的受控命令测试 |
| Z4 | 输入直连、ZMQ 输入、进程管理 | 双臂仿真、输入与操作事件等价 |
| Z5 | Web、无界面、采集、推理、回放整体闭环 | 第一个可独立安装的软件版本 |
| Z6 | 设备适配器、可选 ROS 设备桥 | 逐设备、逐组合开放已验收能力 |
| Z7 | ROS 对外兼容、旧工具与运维路径 | 新旧部署均可复现，发布前完成差异核对 |
| Z8 | 目标机长稳、回退演练与发布 | 只切换全部适用项通过的流程 |

### Z0　冻结功能和可回退基线

- [ ] 记录提交、工作区差异及相关未跟踪文件的清单与校验值。把双手工具、Web 构建产物、工作站改动和实验入口纳入基线。对既有用户改动单独留档，不覆盖或自动提交它们。
- [ ] 拟新增 `docs/testing/transport_baseline/`。按第 6 节编号登记版本、入口、安装命令、设备、输入、预期输出、验证脚本、原始证据和负责人。标明需要外部仓库、GPU、SDK、许可证、设备或现场标定的条件。
- [ ] 在现用 Linux/Humble 主机固定一套已知可用的生产安装和可离线恢复的副本。导出包、入口、CLI 参数、全部 Profile、装配 revision、模型清单、插件来源、Web 路由、ROS 图、类型、QoS、参数、launch 替换和默认值。凭据与标定只存受控引用。
- [ ] 采集可重放的固定输入。至少包括双臂双手、仅左、仅右、控制器与裸手切换、手柄、移动端、标准输入、丢帧、重复、断连、人工接管及录制起止。同步保存归一化帧、控制器目标、回执、反馈、数据集与操作状态。
- [ ] 在旧环境跑第 7 节的现有测试，单列基线缺陷。准备一个旧数据集、一份可用模型清单、一套旧配置和一个独立 wheel 插件作为跨版本样本。先在 fake 上演练旧版恢复。

**出口**　能从证据还原原有启动过程，按用例重放并解释每个失败或跳过。缺少基线的能力继续保留原入口，暂不改其默认行为。

### Z1　建立无 ROS 安装与配置

- [ ] 审计所有包的顶层导入、动态工厂、环境变量、子进程、安装脚本和资源查找。区分 rclpy、生成消息、TF、launch、ros2 CLI、ament 和厂商底层依赖，禁止用伪造 ROS 模块通过安装测试。
- [ ] 按 3.3 实现安装与模型注册。将双手实验中固定的源码脚本与 `.venv/bin/python` 改为可移植入口，保留 `MORLA_BIMANUAL_PYTHON` 及当前工作区启动方式。验证 UI 静态文件、离线模型和数据目录权限。
- [ ] 设计运行配置 schema、provider 注册和预检报告，打通 CLI、Web、插件发现、独立控制器及 kinematics。预检只读元数据，不导入未选 SDK、不打开设备。
- [ ] 在一次性环境构建 wheel，另建干净环境安装，在源码树外执行 `morla-system catalog`、编译、`morla-runtime --models`、`--preflight`、fake 的 `--once`、MuJoCo 启停和 Web 健康检查。比对原模型标识及关联资源，专测缺包错误和重复注册。

**出口**　干净安装可以发现、编译、加载及关闭，未启动任何 ROS 进程。原 Humble 普通安装和 symlink 安装的资产及插件测试保持通过。

### Z2　先接通只读 ZeroMQ

- [ ] 把第 4 节细化为协议表、兼容性测试样本和客户端 API。实现会话握手、状态快照、心跳、健康、事件、诊断订阅和有限超时。默认不给只读进程连接运动端点的权限。
- [ ] 拟新增 `morla-transport inspect`、`watch`、`doctor`，分别展示会话与能力、频率与数据年龄、端点与依赖状态。只读取状态，隐藏令牌和敏感配置。
- [ ] 先在 fake 与 sim 上从同一宿主输出状态，对照现有 Web state 与 ROS 消息。接收端慢启动、掉线、乱序、重连、订阅者暂停及超大帧均有测试，确保状态可重新同步。
- [ ] 用独立 Python 进程运行 IPC 测试。单独测试 TCP 回环、多个订阅者、退出后端点清理、异常重启、不兼容版本、进程阻塞和只读客户端越权。

**出口**　关闭 ZMQ 后原有流程不变。打开只读网关不会额外连接设备、重复运行控制器或影响录制。所有写入尝试被拒绝。

### Z3　统一控制权、命令和停止

- [ ] 从 Web、CLI 和 ROS 入口抽取会话宿主，复用 RuntimeSession、工作站仲裁和操作状态。外部载入快照时调用已有 `verify_resolved` 或等价的可信重编译检查，避免与 Web 的预览校验产生差异。
- [ ] 修正第 4.2 节列出的调用者，使用可控时钟验证租约到期、续租竞争、撤销、令牌轮换、暂停、交接、异步取消和急停锁存。检查 `acquire` 不会绕过已有生产者的显式交接。
- [ ] 建立命令与操作请求通道。派发前再次检查期限，清理旧会话在途任务。设备 I/O 在专属 worker 执行，避免宿主持锁等待网络、SDK、磁盘或线程退出。验证队列满时停止仍能被处理。
- [ ] 统一 stop、异常、信号和启动中途失败的清理流程。保留外部调用者能看到的操作结果，单列未确认的设备与未退出的进程。用故障注入覆盖 UR11、设备停止超时、驱动卡死、记录器写满与迟到启用。

**出口**　fake、sim 的合法请求行为与原流程一致，非法或过期运动命令派发为零。Web、ROS、ZMQ 抢占和故障竞态均有可复现测试。真机新写入端点仍关闭。

### Z4　解除输入和 ROS 节点绑定

- [ ] 从 [Quest ROS 节点](../src/common/morla_input/morla_input/quest3_udp_mocap.py) 分离网络接收、握手、时钟映射、PacketGuard、Unity 坐标转换、IOBT/手腕数据选择、超时和断连。原 ROS 节点与直连路径共用解析器，复用 [快照 v3](../src/common/morla_input/morla_input/quest_snapshot.py) 和 [事件解码](../src/common/morla_input/morla_input/quest_events.py)。双手录制工具只作为直连参考，不能代替在线控制校验。
- [ ] 提供直接输入、ZMQ 输入和原 ROS 输入管理器。统一 `start/close/on_frame/on_event/on_disconnect`、来源状态与进程状态。接入 ControlHost、ComposableService、session_cli、RuntimeSession.preflight、组件描述和 Web 表单。
- [ ] 先跑标准输入 → 双臂 fake，再跑 Quest 回放 → 双臂与手仿真。验证左右侧部分更新、单侧控制时的双侧操作键、丢 ACK、按钮去重、按住释放、握持失效、坐标系变化和重连重建锚点。
- [ ] 逐个适配 SDL/Xbox、Vader5、手套、移动端及操作源。保留 `auto/managed/external`、共享进程 key、退出码和来源归属。相同 Quest 端口只有一个采集者，Web 预览和双手实验可订阅已有输出，不能为同一输入重复绑定端口。

**出口**　同一原始流经直连、ZMQ 和 ROS 转换后的端口、事件次数、过滤状态与目标符合基线。输入中断后旧姿态不能因新按钮或重连重新生效。

### Z5　跑通独立软件闭环

- [ ] 保留 HTTP API v2、移动端配对、工作站键盘、监控、诊断下载与 WebSocket 事件。显示所选 provider、桥接需求、设备来源、延迟、掉线、授权和停止状态。Web 关闭与无界面退出共用清理步骤。
- [ ] 优先直连 UVC、仿真相机和已有 SDK 相机。ROS Image/CompressedImage 作为可选输入保留。分离预览与采集，实测带宽或拷贝超限后再引入共享内存，另验帧覆盖、消费者崩溃与资源回收。
- [ ] 接通原有采集回调、对齐、清洗、验证、LeRobot 转换、回放和远程推理。启用无界面录制时显式注入操作回调。未启用时返回明确的能力缺失，禁止操作成功但未录制。
- [ ] 验证同一会话的策略、人工、回放和工作位切换。测试迟到模型结果、模型超时、动作维数错误、记录中断、预览慢消费者和空间不足。迁移语音、踏板、按键时保留命令路由和确认流程。
- [ ] 交付两份可复制的示例及锁定依赖，一份纯 fake，一份 Quest 回放 + MuJoCo + 采集与回放。均覆盖 CLI 和 Web，默认不连接真实硬件。

**出口**　通过第 1 节首个里程碑。用原数据读取器和训练入口抽检新录制结果，并用新环境读取历史数据。记录本次验证的模型版本，模拟预测器与真实模型分栏。

### Z6　按物理设备迁移真机

- [ ] 先以 fake 适配器完成 ROS 设备桥 ↔ ZMQ 宿主的接口联调。复用现有 `NativeDeviceSession` 的设备共享和生命周期，桥端只负责驱动层，不递归启动完整 RuntimeSession。显式区分“外部 ROS 客户端接入宿主”和“宿主调用 ROS 驱动”，禁止环路转发。
- [ ] 先移植已有 SDK 接口，再拆分依赖 ROS 节点的驱动。每一行独立交付驱动、配置、人工验收单和旧入口复测记录。设备顺序为建议，现场可用性只影响相应设备。
- [ ] 每个设备先做模拟 SDK、协议回放与只读反馈核对，再按已有现场手册和设备许可验证停止与有限动作。验证真实反馈、控制方向、单位、关节映射、失联、退出、资源重开与同板并发。已限制运动的设备只验证拒绝路径。
- [ ] 影子对照仅消费已采集输入与反馈，输出送入记录器或 fake。真实设备始终只有一个写入者。若独立 SDK 缺失或不能分发，保留用户已有 SDK 安装和可选桥接说明。

| 批次 | 设备与迁移重点 | 必须单独保留或验证 |
|---|---|---|
| A1 | [CR5](../src/robots/dobot/morla_cr5_driver/README.md)、[FR3](../src/robots/fairino/morla_fr3_driver/README.md) | CR5 的控制/运动/反馈通道、角度转换、迟到应答及实测使能。FR3 的 SDK 进程隔离、反馈端口、超时与本地 IK。各自复测 VR、相机和仿真 |
| A2 | [EPG50-060](../src/robots/jodell/morla_epg_driver/README.md)、[LoopHand](../src/robots/loophand/morla_loophand_driver/README.md)、[GaiaHand 20](../src/robots/stellarobot/morla_gaiahand_driver/README.md) | EPG 保留米制开口与未验证反馈标志。既有断链继续运动记录为 FAIL，不能据配置布尔值判通过。LoopHand、GaiaHand 保持实体只读，验证误调用无法使能或发送运动目标 |
| A3 | [MMK2](../src/robots/airbot/morla_mmk2_driver/README.md) | 一个物理 SDK 会话、整机多端口、底盘速度/里程计、头部/升降/双臂/夹爪、RGB-D、IMU 与激光按真实能力区分。保持 `allow_motion=false` 默认值，不把软件授权当作硬件使能 |
| B1 | [Nero](../src/robots/nero/nero_robot_control/nero_robot_control/driver_core.py) | 复用 driver_core、sdk_adapter 与分段轨迹。核对 CAN 设备映射、J2 零位、J7 顺序、左右镜像、首帧实测建锚、工作位、软释放及看门狗 |
| B2 | [XHand](../src/robots/xhand/xhand_adapter/xhand_adapter/core.py) | 封装厂商库或独立原生进程。保持左右手身份、12 关节顺序、限位、触觉、重定向状态及独占锁。联调 Nero 双臂与双手 |
| B3 | [Astral](../src/robots/astral/astral_robot_control/README.md)、[Wuji](../src/robots/wuji/wujihandros2/README.md) | Astral 臂和夹爪同板只开一次，按板停止。命令回显保留 `measured=false`。Wuji 核对序列号、左右手、关节和触觉映射，兼容 C++ 驱动。复测双臂、夹爪与 Wuji 混合装配 |

**出口**　每个设备按“独立可用 / 需 ROS 桥 / 仅旧入口 / 只读 / 阻塞”记录，附具体系统、固件、SDK、装配和证据。桥接通过不计入无 ROS 通过。任何未确认停止或装配外写入都阻止切换该路径。

### Z7　兼容 ROS 生态与历史工作流

- [ ] 保留 `morla_interfaces` 的 5 个 msg 与 2 个 srv，以及 `runtime_node`、`joint_state_runtime_node`、`system.launch.py` 和设备单独 launch。比对实际 ROS 图、命名空间、remap、QoS、消息字段、频率、时间戳、frame_id 和 TF。单独验证 RELIABLE 驱动命令与传感器反馈匹配。
- [ ] 在 Humble 环境以未修改的旧客户端验收 `~/commands`、`~/receipts`、`~/state`、`~/health`、`~/operation`、`~/authority`，以及按能力提供的 JointState、TwistStamped、Odometry、CompressedImage 和输入 ACK。旧客户端所需字段在桥内显式转换。
- [ ] 复测 `morla_web_manager` v1、旧 Profile、`/morla/control/*` 协调器、键盘与控制器启动门禁、ROS 监控、录包和回放。保留原 `operation_id` 的异步状态和策略/手动写入者冻结。测试现有启动脚本与系统服务的环境隔离。
- [ ] 区分依赖 ROS 工具的功能与可独立业务。对尚无 ZMQ 等价路径的业务，逐一登记原因和后续移植任务。钢琴、双手实验、语音脚踏及外部组件分别跑完整操作。切换时保持旧数据和标定可读，不合并互斥的设备控制会话。

**出口**　历史用户无需修改部署即可继续走已保留路径。独立安装不加载 ROS 插件。两套环境共存时不重复发现同一插件、不重复订阅同一输入、不并发驱动同一设备。

### Z8　发布、观察与回退

- [ ] 按第 7 节在目标机对照性能、故障恢复和长稳。先发布可选安装包，再在一个已通过的工作流试用，最后只更新已批准流程的新建模板。旧装配不批量改写。
- [ ] 更新项目 README、安装说明、设备接入指南、Web 状态页、故障定位手册和版本说明。提供独立、混合及原版三套启动示例与支持矩阵。
- [ ] 在目标环境照第 8 节演练恢复，同一旧配置重新启动并核对数据、设备身份与未激活状态。归档证据、未完成项和可恢复构件。

**出口**　通过全部适用项后才更新支持声明。保留可选 ROS 2 兼容包和验证任务。删除旧入口、停用旧数据格式或停止维护 Humble 均不在本计划范围内。

## 6. 现有功能回归矩阵

Z0 将下表展开为逐用例清单，绑定到 [主机验收手册](testing/host_build_and_hardware_acceptance.md)、[逐用例模板](testing/host_acceptance_report_template.md) 与 [已有验证规范](architecture_refactor/VALIDATION.md)。每行分别填写原版、升级后 ROS 兼容、无 ROS 独立、混合四栏结果。表中列出最低覆盖，基线发现的其他已用功能必须追加。

| ID | 必须保留的使用场景 | 核对结果与证据 |
|---|---|---|
| F01 | 安装、目录、外部 wheel、组件 SDK、Profile 导入、编译、diff、保存与重启 | 完整 ID 集合、能力、绑定、资源、模型和静态页可用。未知插件、不合法路径、重复实现明确失败。按 B01–B05、U01、U08 验证 |
| F02 | Quest 有线/无线 TCP、UDP，控制器、裸手、左右侧、头部和腕部，双手异步与操作键 | 旧包和新包同轨迹重放。检查坐标、手性、端口年龄、模式切换、触发次数、掉线与重新建锚。按 Q01–Q03、U02–U05 验证 |
| F03 | SDL/Xbox、Vader5、手套、移动端配对、标准输入、第三方源 | 轴顺序、死区、标量、开口单位、按钮、配对失效、托管/外部/共享进程及端口回收。按 S01–S03、V01–V04 验证 |
| F04 | 单臂、双臂、夹爪、单手、双手、整机、混合装配和外部控制器 | FK/IK、工具坐标、关节镜像、姿态重锚、滤波、限位、全组失败与局部反馈。保留 DexPilot、GeoRT、CausalGeoRT、pinch、trigger 和 scalar 映射 |
| F05 | MuJoCo 共享场景、物理与运动学模式、交互窗口、Web 预览、离屏相机 | 场景安装、关节和 actuator 索引、被动关节、重置、切模式、无渲染上下文错误、仿真时间与实测来源区分 |
| F06 | 全部真机、独立 ROS 驱动和已知组合 | 对 Z6 每行按设备再分解。至少复测 Nero + XHand、Astral + 夹爪/Wuji、CR5 + EPG/LoopHand、FR3、MMK2 及 GaiaHand 左右手原有能力。按 C、L、E、N 系列及设备手册验证 |
| F07 | UVC、ROS 图像、SDK/仿真相机、Quest 视频回传、触觉和通用传感器 | 多端口映射、RGB/深度、图像编码、WebRTC、预览开关、录制帧号、样本来源、有效位、缺样与实际带宽 |
| F08 | Web v1/v2、工作站、浏览器键盘、CLI、无界面、诊断日志 | 真实浏览器完成配置、预检、显式激活、暂停、工作位、录制、切换、急停、复位、停止。核对页面与设备状态、错误码、诊断下载、断开重连。按 W01–W02、U06 验证 |
| F09 | 原始 HDF5、对齐、修复、导出 LeRobot、数据浏览与回放 | 旧读新、新读旧，比较字段、维度、schema/layout、时间轴、相机键、触觉、动作来源和无效帧。录制队列溢出、磁盘满及异常关闭须可辨识 |
| F10 | ACT、OpenPI/π0.5、训练特征、远程推理、HITL 与策略接管 | 原客户端与服务端互通。校验模型清单、归一化、动作分块、人工接管和交还、旧推理结果拦截。按 D01–D03 验证，真实模型和 stub 分开 |
| F11 | [操作控制](operator_control.md)、主机与 Quest 麦克风、USB 脚踏、VR 按键 | 开始与暂停跟随、采集暂停与恢复、保存、丢弃二次确认、重复事件去重、语音否定句、失联释放 |
| F12 | [钢琴工作流](piano/web-operation.md)、旧 Profile、Nero 启动、Jetson 运维 | 独立引擎、曲库、标定、手部参考、工作位、回放、心跳恢复与设备互斥。原 ROS 运维入口单列，不将组合式冒烟结果套用到钢琴 |
| F13 | [双手实验](bimanual.md)、桌面启动、Web HandLab、离线评估 | UDP、TCP、ROS 订阅、标定和四段试验，XX/GG/XG/GX 配对、报告下载、MuJoCo 回放。无真实设备时可完成合成自检，保留来源标记 |
| F14 | ROS 工具与桥接、外部消息消费者、真实进程生命周期 | 旧版客户端收发、QoS、TF、rosbag、独立与混合模式、端口释放、锁冲突、重启和关停。按 R01–R04、U04、U07 验证 |
| F15 | 故障恢复、性能、长稳与回退 | 禁止越权、重复动作和旧帧重放。给出 P01–P03 的原始指标和恢复演练记录 |

## 7. 验收与持续集成

### 7.1 当前可复用的测试入口

以下命令在仓库根目录执行，分组使用独立环境和临时输出目录。它们是实施时的回归入口，本文没有执行整套验收。每组必须记录解释器路径、依赖、提交与工作区摘要、返回码、通过/失败/跳过列表及原始日志。

**已有源码测试**　在配好项目依赖和测试插件的隔离环境中运行。部分脚本会注入 PYTHONPATH 或 AMENT_PREFIX_PATH，不能用其成功证明 wheel 可独立安装。

```bash
set -e
for layer in pure fake external sim web learning; do
  bash scripts/test_composable.sh --layer "$layer"
done
bash scripts/test_fr3.sh
bash scripts/test_mmk2.sh
bash scripts/test_mmk2_driver.sh
MORLA_DATA_PYTHON="$(command -v python)" bash scripts/test_offline.sh
python -m pytest -q tools/bimanual src/common/morla_web_manager/test/test_hand_lab.py
```

最后一项要求当前测试环境能直接导入工作区对应的 Python 包。外部插件另跑 [独立 wheel 示例](../examples/external_components/README.md)，测试额外安装一个第三方包时无需改 MORLA 公共代码。

**Web 回归**　在独立检出目录使用与 CI 相同的 Node 版本。构建会更新 dist，勿覆盖现场正在运行的前端。

```bash
set -e
cd src/common/morla_web_manager/web
npm ci
npm run test:workcell
node --test test/pianoHeartbeat.test.cjs test/pianoRecovery.test.cjs
npm run build
```

再按 [浏览器脚本](../src/common/morla_web_manager/web/test/composable_browser.mjs) 准备隔离服务和浏览器，跑实际端到端场景，补充手部实验、控制权切换和后端故障用例。保留页面错误、截图和写入的样本。参考 [工作站全流程记录](testing/WEB_WORKSTATION_FULL_FLOW_2026-11-09.md)。

**现有 ROS 回归**　在已配置 Humble 的隔离 Linux 工作区，使用系统 Python，选择不与现场冲突的 DDS 域和测试存储。先检查依赖与当前主机的测试许可。

```bash
set -e
bash scripts/build.sh --mode symlink
source install/setup.bash
python3 -m morla_core.profile validate-all
bash scripts/test_ros.sh
bash scripts/test_policy.sh
bash scripts/test_sim_integration.sh
bash scripts/test_astral_sim_integration.sh
```

普通安装在另一干净工作区执行 `bash scripts/build.sh --mode regular`，加载 `install_regular/setup.bash`，按 B03–B05 验证安装资源。现有部分脚本固定加载 `install/setup.bash`，需增加可选安装根参数或单独验证实际加载路径。不能把两次 symlink 测试当成两种布局通过。

### 7.2 拟新增测试任务

在 [现有 CI](../.github/workflows/composable.yml) 保留源码、ROS 模型和前端任务，分层增加以下测试。单元测试可用受控时钟，多进程测试须实际启动不同进程并通过真实套接字收发。

| 任务 | 最晚接入 | 放行条件 |
|---|---|---|
| `standalone-install` | Z1 | 分离构建与安装环境。安装环境不含 ROS、ament、源码树或可编辑安装，不继承 PYTHONPATH。最小核心包与完整软件包分别验证，缺少可选包不影响无关入口 |
| `transport-contract` | Z2 | 固定协议样例往返、未知版本、畸形帧、大小限制、首帧丢失、慢消费者、快照与流衔接、断开重连、端点被占用和退出回收 |
| `authority-faults` | Z3 | 无权限、过期、乱序、重复、非法数值、错误单位、资源越界、回执丢失、迟到激活、部分失败、并发切换和取消。断网恢复无自动动作 |
| `input-parity` | Z4 | 同一输入经直接调用、ZMQ、ROS 产生等价端口、绑定目标及动作。覆盖左右手异步、字段年龄、重连重置、共享托管与 external 进程 |
| `standalone-e2e` | Z5 | 无 ROS 的 Web 和 CLI 双链路，真实 ZMQ 输入进程、MuJoCo、采集、旧数据读写、回放和模拟策略接管至少各一次 |
| `ros-compat` 与 `mixed-bridge` | Z6–Z7 | 旧客户端不改代码，ROS 和 ZMQ 双向转换，服务状态、QoS、驱动锁、DDS 域隔离、子进程退出与重复启动均符合定义 |
| `release-qualification` | Z8 | 在指定目标机运行长稳与回退，逐设备签收只读、可控、桥接或阻塞状态。普通 CI 不自动连接真机 |

每个变更运行受影响用例及核心回归。合并前运行全软件矩阵。夜间或候选版本执行完整安装、双环境联调及长稳。未接入 CI 的硬件、GPU、外部模型和浏览器场景必须保留独立验收记录。

### 7.3 等价性、性能和恢复判据

1. **功能**　以 Z0 的合法请求为准。按场景重放，对齐来源、序号和操作 ID。离散事件的类型、顺序、目标、成功次数必须一致。坐标、IK、滤波与动作数值按设备和算法预先写明绝对/相对容差，保留最大误差与首个差异位置。随机模型固定种子或使用录制输出对照，另测实时模型。
2. **数据**　逐项核对关节名称与单位、帧约定、特征顺序、相机键、样本有效位、动作来源、时间单调性、数据段边界及模型输入张量。只替换传输时，训练特征、布局与标定语义不变。每个采集缺口均能归因，静默丢样、静默截断或把回显标为实测的次数为零。
3. **控制**　未授权、越界、过期和旧代次派发次数均为零。对同一请求的实际副作用至多一次。无误停 external 进程、无遗留自有驱动写入、无第二写入者。软件超时、设备停止确认与真实物理停止分别记录，按设备已有规范判定。
4. **时延**　在同一目标机、配置和负载下交替运行原 ROS、进程内和 ZMQ 路径。逐段测输入 → 归一化 → 绑定/IK → 派发 → SDK → 实测反馈，分别统计 p50/p95/p99/max、有效更新率、超期、队列峰值、丢帧、CPU/RSS。保留 [已有基准](../scripts/benchmark_composable.py) 作为进程内参考，增加实际 IPC 与桥接基准。单独的消息往返测试不能推导端到端收益。
5. **预算**　沿用 [现有验收目标第 12 节](architecture_refactor/VALIDATION.md)。新增同机路由开销 p99 ≤ min(2 ms, 0.2 × 执行周期)，输入至派发 p99 相对等价旧路径增幅 ≤ 10%，且低于对应绑定的最大年龄。多臂同步另测派发偏差和实际执行偏差。设备频率和实机时限在 Z0 固定，不通过放宽 TTL 达标。
6. **满载与长稳**　先单输入、单臂，再双臂双手，加入三路 640×480@30fps、30fps 采集、Web 预览和策略负载，另跑实际部署档。固定负载预热 1 小时后至少测 1 小时，稳态 RSS 增长目标低于 10%，队列有界。软件集成长稳至少 8 小时，期间切换录制段、断开输入、重连、暂停推理、切换预览。实机时长单列。
7. **故障恢复**　用 fake 注入子进程退出、宿主崩溃、磁盘不足、连接中断、消息积压、旧会话重放和停止超时。检查重启回到未激活状态，执行器不会收到历史目标。真实设备的失联与停止验证遵守对应设备手册，保留独立硬件防护。

### 7.4 单条证据模板

按 `工作流 ID / 环境 / 版本 / 场景` 保存日志和摘要。各栏使用 `PASS`、`FAIL`、`BLOCKED`、`NOT_RUN` 或 `N/A`。N/A 需列适用理由，如 ROS 图检查只适用于安装 ROS 的环境。禁止将尚未移植的核心业务填成 N/A。

| 用例 | 原版 | 升级后 ROS | 独立 Conda | 混合桥接 | 输入/装配/设备 | 差异与证据 | 默认切换 |
|---|---|---|---|---|---|---|---|
| F02 双侧部分帧回放 | NOT_RUN | NOT_RUN | NOT_RUN | NOT_RUN | 待冻结 | 待补 | 否 |

每条记录补齐执行人、复核人、命令、退出码、版本、SDK/固件、协议、时钟域、样本数、容差、失败工单和复测结论。候选版本须提供基线与新结果的用例级差异，检查消失的用例和新增跳过，不能只对比通过总数。

## 8. 发布与回退操作

**触发条件**　出现未授权运动、停止未确认、错误设备路由、旧命令重放、数据损坏或模型语义错误，立即停止该组迁移和发布。合法旧流程失败、性能预算不达标、资源泄漏或缺少适用验收证据时，禁止变更该组默认值。

**发布前保留**　上一已验收运行包、独立 Conda 环境与 ROS 安装树、前端产物、插件清单、设备 SDK 与固件引用、配置 revision、标定引用、数据格式版本、服务启动参数和回退记录。新旧版本使用隔离的配置副本和输出目录，继续使用同一物理设备互斥机制。

**回退顺序**

1. 冻结新请求和运动输出，按工作流停止并确认设备状态。停止不确定时按设备现场规范处理，确认前禁止启动另一套驱动。
2. 完成或标记未完成录制，保存原始数据、诊断、请求与回执。核对输入 PID、驱动 PID、共享连接、端点和锁。不得靠删除锁文件、强行抢占端口或并行启动旧进程回退。
3. 恢复上一套已验收的解释器、依赖、安装树、Web 静态文件、运行配置和装配 revision。保持新数据只读，不原地降级 schema 或覆盖标定。涉及旧 ROS 系统时从独立系统 Python 环境启动。
4. 先执行预检、fake 或只读检查，核对设备身份、坐标、反馈来源和未激活状态。由现场人员按原流程显式恢复所需业务。不得自动重放上次命令或继续未完成的轨迹。
5. 保存恢复耗时、停机区间、数据缺口和复测结果。修复后重跑同一场景及关联矩阵，通过后才重新选择新默认值。

**完成定义**　F01–F15 每项均有明确结果，全部既有可用流程在保留路径通过回归。标称可独立运行的流程同时通过干净安装、等价性、性能和恢复验收。依赖 ROS 的兼容项有明确安装入口与持续测试。现场未验证的能力继续显示限制，发布说明不得宣称全设备已脱离 ROS。
