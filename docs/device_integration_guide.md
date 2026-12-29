# MORLA 设备移植与接入指南

2026-12-29 同步（源码基线 `5d5f914`）：对齐 11–12 月四项公共层演进——`CartesianController.step_cap` 恢复按绑定显式开启（[MMK2 公共层审计](integrations/MMK2_SHARED_LAYER_AUDIT_2026-11-16.md)）、外部独立 Wheel 与 `port_roles`/`sample_fields` 结构化采集（[外部组件实施日志](architecture_refactor/EXTERNAL_COMPONENT_IMPLEMENTATION_2026-11-18.md)）、Web 诊断默认摘要模式（[Web 诊断变更](integrations/CHANGE_LOG_WEB_DIAGNOSTICS_2026-11-18.md)）、以及独立描述包 `morla_models` 与重定向下沉各机器人包（[描述资产统一日志](architecture_refactor/ROBOT_DESCRIPTION_IMPLEMENTATION_2026-12-17.md)）。

2026-11-10：新增 [MMK2 原生 SDK / ROS 2 / Web 驱动接入](integrations/MMK2_SDK_DRIVER.md)，默认只读，实体与 ROS/DDS 待现场验收。

FR3 当前 SDK 已切换为 V2.1.5 / Robot V3.8.5（20003 + 20004，支持 V3.8.25-QX 960 字节反馈帧），详见 [SDK 迁移说明](integrations/FR3_SDK_2_1_5_MIGRATION.md)；实体机械臂验收仍以现场部署记录为准。

2026-11-06 更新：Web 预设、表单、控制器兼容性/默认值和共享仿真资源改为 descriptor 驱动，参见 [接入声明规范](integrations/PLUGIN_DRIVEN_PORTING.md)。新机器人无需修改前后端品牌列表；实际工厂、模型和现场标定仍须验收。

> 当前接线基线：2026-12-27 工作区（`5d5f914`，统一组合起点 `c1896c6`）。阶段演进与验收见 [统一实现记录](architecture_refactor/UNIFIED_IMPLEMENTATION.md)、[外部插件实施](architecture_refactor/EXTERNAL_COMPONENT_IMPLEMENTATION_2026-11-18.md) 与 [描述资产统一](architecture_refactor/ROBOT_DESCRIPTION_IMPLEMENTATION_2026-12-17.md)。本文面向机械臂、夹爪、灵巧手、VR、手套、手柄、手机、外骨骼、相机和传感器接入。
>
> 本文规定接入工作及交付要求，不授予任何设备“已通过实机验收”的状态。后续开发应先核对本文与当时源码；存在差异时，以实际接口、测试和部署证据为依据，同时更新本文。文中的“必须”是接入要求，不表示当前程序已自动检查所有要求。

实际教学实例：[从 FR3 实例学习新机械臂移植](integrations/FR3_PORTING_TUTORIAL.md)，配套[移植工作单](integrations/ROBOT_PORTING_WORKSHEET.md)。该实例覆盖 SDK 到 ROS/Web 的完整软件路径，并说明仍需手工处理的框架扩展点及未实现/未验收能力。

## 目录

1. [架构与接入边界](#1-架构与接入边界)
2. [接入前必须收齐的资料](#2-接入前必须收齐的资料)
3. [所有设备共用的契约](#3-所有设备共用的契约)
4. [组件包、注册与 Adapter 接口](#4-组件包注册与-adapter-接口)
5. [机械臂、夹爪与灵巧手](#5-机械臂夹爪与灵巧手)
6. [VR、手套、手柄、手机与外骨骼](#6-vr手套手柄手机与外骨骼)
7. [相机](#7-相机)
8. [通用传感器、USB 脚踏板与操作事件](#8-通用传感器usb-脚踏板与操作事件)
9. [数据、训练、推理与回放](#9-数据训练推理与回放)
10. [配置与离线接入样例](#10-配置与离线接入样例)
11. [验收步骤和完成条件](#11-验收步骤和完成条件)
12. [已知接线限制与扩展位置](#12-已知接线限制与扩展位置)
13. [每次接入的交付模板](#13-每次接入的交付模板)

## 1. 架构与接入边界

### 1.1 新接入的主线

MORLA 的核心是把设备能力、物理安装、控制权、输入意图和数据身份分开管理，再用同一份编译快照连接遥操、采集、推理与回放。

```text
静态 ComponentDescriptor（组件能力，不连接设备）
  + AssemblySpec（实例、机械连接、输入绑定、采集布局）
  + DeploymentBinding（设备身份、总线、安装标定、验证记录）
    → compile_system()
    → resolved_system.json + capture_schema（SchemaV3）+ 身份哈希
        ├─ RuntimeSession：资源锁 → configure → 准备 → 显式激活
        ├─ 输入源 → InputFrame → BindingController / IK / retarget
        │                         → 带 session/序号字段（不作门禁）的 CommandEnvelope
        ├─ 策略 / 回放 ────────────→ 同一个 runtime 命令网关
        │                           → 单组件 target → Adapter → SDK / 驱动
        └─ Adapter.read / health ← 实测反馈、图像、传感器
                                    → recorder → raw → 对齐/验证/导出
```

职责落点：

- `morla_core`：静态目录、装配编译、具名关节、坐标及数据契约；旧版通用验证门禁已简化，但仍校验结构/端口/控制器兼容性、Quest 3D `input_basis_id`/`input_rotation`、锚定标量 `output_range`，以及外部 wheel 插件声明的 `configuration_schema`；不应为了发现设备而 import 厂商 SDK。
- `morla_runtime`：生命周期、资源占用、控制权、命令校验、停止、设备后端与公共 MuJoCo 单场景构建（`morla_runtime/composable_scene.py`）；提供唯一的运动写入边界。
- `morla_input`：设备协议接收、标准化、输入来源/序号/时效；不决定机器人关节怎么动。
- `morla_teleop`：将输入意图映射成目标关节；处理增量锚点、IK 与插件化手部重定向加载。
- `morla_data_collect`：按冻结契约录制和处理数据，不解析每一家厂商的私有报文。
- `morla_learning`、`morla_policy_inference`：特征/几何/归一化握手、模型桥、推理和回放。
- `morla_web_manager`：编译保存、会话操作、输入接线、采集、策略与交互；实际写入仍交给 runtime。
- `morla_operator_control`：现有脚踏、语音、手柄按钮的离散操作路由，主要连接旧 Profile 控制/采集链。
- 独立机器人描述包（如 `fr3_description`、`cr5_description`、`astral_description`、`nero_description`、`xhand_description`、`morla_wuji_description`、`mmk2_description`）：持有各自 URDF/MJCF/网格并通过 `morla_models`（`models.json`）注册；`src/robot_description` 保留历史 `package://robot_description/` 兼容视图、冻结清单检查与 `composable_scene.py` 转发入口。

主要源码：[compiler.py](../src/common/morla_core/morla_core/composition/compiler.py)、[session.py](../src/common/morla_runtime/morla_runtime/session.py)、[composable_service.py](../src/common/morla_web_manager/morla_web_manager/composable_service.py)。

### 1.2 新旧链路不能混用

旧入口 `morla_bringup/launch/robot.launch.py` 以 Profile 选择 Astral/Nero 栈；旧 `FrozenSchema`/Schema v2 及旧 ROS 命令话题仍用于兼容。

新入口是 `system.launch.py` / `morla-runtime`，以及组合 Web 的 `/api/v2`。新设备原则上先实现组件契约和组合链路；确有旧 Profile 使用需求时，再单独实现兼容接线。不要仅往 `robots.yaml` 添加名字，就认为新组合系统已接入。

`system.launch.py` 当前只启动 runtime ROS 网关，**不会自动启动完整输入源、绑定控制器、录制和 Web 服务**。`RuntimeSession` 本身也不会执行 `resolved.bindings`；当前完整输入映射由 `ComposableService` 驱动。无 Web 部署必须提供等价的输入/控制调度宿主，并持续调用 `tick()`。

重构后的代码已存在；旧 [项目导览](project_architecture_guide.md) 的 2026-10-19 结构说明、重构计划和历史日志不能当作当前 API。实现/验收状态另见 [重构提交记录](architecture_refactor/CHANGE_LOG_2026-10-28.md)、[验收规格](architecture_refactor/VALIDATION.md)。

### 1.3 按能力拆组件，不按品牌拆主程序

- 机械臂、夹爪、灵巧手、主动外骨骼驱动属于 `actuator`。
- VR、手套、手柄、手机、被动外骨骼编码器的操作意图属于 `input`。
- RGB 相机、力/力矩、触觉、IMU、温度等属于 `sensor`；相机没有单独的 `kind: camera`。
- IK、重定向、比例映射属于 controller；不要藏在相机或硬件驱动里。
- 多个逻辑执行器可以共用一个物理 `device_session`，但必须明确共享总线/控制板的操作范围。
- 同一设备可同时提供不同能力。例如灵巧手输出关节反馈和触觉；外骨骼既是输入又施加力时，应拆分输入与执行能力，共享会话但分别授权。
- 来自同一示例项目、同时用于一次抓取任务的机械臂和手，仍分别建立独立设备包。每包独立持有 descriptor、Adapter、SDK/协议依赖、配置、启动与测试；组合关系只通过 Assembly/Deployment 表达，不建立绑定两种设备的联合驱动包。可复用的品牌无关机制放公共层，不能让一个设备包 import 另一个设备包来获取通用功能。
- 脚踏的“录制开始”是离散操作事件；“踩住才能运动”是连续 deadman；模拟踏板压力是数值传感器。三者需要不同接线，不能只用一个 `pressed` 字段混代。

## 2. 接入前必须收齐的资料

先完成第 13 节的接入记录，再写真实驱动。缺少资料时明确标记未知，并保持对应能力不可用。

### 2.1 所有设备

- 厂商、型号、硬件版本、固件、SDK/驱动版本、依赖来源和许可证；目标 OS/CPU/ROS/Python 版本。
- 稳定身份：序列号、USB VID/PID 与接口号、CAN 总线及节点 ID、串口身份、网络地址与设备指纹。地址与设备身份分别记录。
- 连接方式、权限、供电、带宽、实际采样/控制频率、最大消息大小、超时行为、断连/重连行为。
- 最小厂商收发示例、有效/无效报文样本、错误码、是否阻塞以及 SDK 线程安全要求。
- 时间戳来自哪里、单位是什么、是否回绕/复位、主机接收时间如何取得。
- 标定文件、版本、内容摘要、安装照片/尺寸及可复现的验证方法。

### 2.2 执行器增加

- 每个可控关节名称、类型、正方向、零点、单位、硬限位/软限位、速度/加速度/力矩限制和来源。
- SDK 的目标模式是位置、速度、力矩还是阻抗；是否缓存旧目标；使能是否立即执行旧目标。
- 测量值与命令回显的区分，反馈有效性、反馈频率、状态/错误读取方式。
- 停止、保持、失能、制动、急停的实际作用；通信中断后设备如何停止，停止是否影响同板其他关节。
- URDF/MJCF、关节到 SDK/模型的映射、基座/法兰/TCP、载荷与安装偏置；HOME/工作位是否涉及碰撞风险。

### 2.3 输入与传感器增加

- 轴/按钮/关键点拓扑、左/右侧、标称范围、中立值、死区、噪声、饱和、置信度、掉点处理。
- 坐标系左右手性、轴方向、位置单位、四元数顺序、位姿相对哪个 frame。
- 配对、重置原点、退出应用、失焦、熄屏、蓝牙掉线等状态是否有明确事件。
- 相机的编码、分辨率、曝光/增益、实际帧率、内外参、畸变、光学坐标、是否硬件同步。
- 力/触觉的单位、零偏、温漂、量程、通道顺序、有效掩码；原始 ADC/count 值不能直接标成 N 或 N·m。

## 3. 所有设备共用的契约

### 3.1 五类身份必须分开

1. `plugin_id + plugin_version`：设备类型/实现版本，例如 `vendor.arm`、`1.0.0`，不是一台硬件的序列号。
2. `instance_id`：本装配中的逻辑角色，例如 `left_arm`、`wrist_camera`；稳定小写标识，影响特征名称。
3. Deployment 的 `device_id`、资源键和 DeviceSession 的 `session_id`：物理设备、独占资源及共享连接身份。
4. RuntimeSession 的 `session_id`：每次运行新生成的会话身份；不能与 DeviceSession ID 混为一谈。
5. 输入 `source_id/source_epoch/sequence`（仍用于拒绝重放/过期输入）与命令信封 `producer/token/epoch/sequence`（2026-10-30 回退后只携带，不校验）；二者不可互换，也不能把命令字段当作输入时效保护。

同一物理设备的资源键必须规范一致。不能用串口别名、不同 CAN 名称或不同 IP 字符串创建两套锁后同时控制一块板。共享连接使用 `session_family`、`sharing: session` 和一致的 DeviceSession；不同协议/不同后端不能强行共享。

### 3.2 端口与数值语义

端口 `direction` 是**相对组件**：输入设备输出 pose/axes；执行器输入 target、输出 feedback。端口应声明 `semantic`、`dim`、`unit`、`dtype`、`codec`，必要时声明 frame、shape、更新范围和有效性。

- 关节角用 `rad`，角速度用 `rad/s`；平移明确采用 `m`/`m/s`。
- 闭合比例统一明确为 `ratio`，通常 `0=完全打开，1=完全闭合`。夹爪开口宽度 `m` 与比例不能共用一个无说明字段。
- 位置、速度、力矩、增量、绝对值分别声明；不因数值维度相同就连接。
- 每个向量有完整、固定的名称和顺序。Adapter 收到 target 时必须严格遵守 descriptor 的 canonical 关节顺序；底层返回乱序名称时先校验集合，再重排。
- `NaN/Inf`、重复/缺失/未知关节、单位不匹配和维度错误应拒绝。缺失反馈不能补零伪装正常。
- 只读传感器无需提供动作端口；`state_dim` 与 `action_dim` 可以不同，甚至不含相机。

编译器目前会把不少 numeric stream 标成 `sensor_msgs/msg/JointState`。这不意味着任意传感器实际必须发 JointState，也不意味着已实现该 ROS 订阅；组合 recorder 主要读取 Adapter 的 `ports` 字典。传输与存储契约需分别验证。

### 3.3 坐标、零位和几何对齐

通用数学约定见 [coordinates.py](../src/common/morla_core/morla_core/coordinates.py)：列向量；`T_target_from_source` 表示把 source 坐标转换到 target；URDF RPY 为 `Rz(yaw) Ry(pitch) Rx(roll)`。

接入时必须给出：

- `world/workcell → robot base → flange → connector/mount → tool/TCP` 的方向、单位与变换。
- 输入设备 frame → 选定遥操参考 frame → 机器人基座/求解器参考 frame 的变换。
- canonical joint ↔ SDK joint ↔ URDF/MJCF joint 的双向名称、符号、零位偏置和单位映射。
- FK 的末端究竟是 `solver_tip`、法兰还是任务 TCP；IK 的目标必须先转成求解器需要的末端。

建议在接入记录中明确写出单关节公式，例如 `q_canonical = sign * scale * q_driver + offset`，以及反变换；标出 scale 是否含度转弧度。可使用 [joint_mapping.py](../src/common/morla_core/morla_core/joint_mapping.py) 做严格具名映射，但比例单位换算及异名映射仍需显式实现。正反变换、速度符号、限位转换都要测试。

当前 pose 控制器按 `position=[x,y,z]`、`quaternion=[qx,qy,qz,qw]` 读取；mount 的七元素格式同样为 `[x,y,z,qx,qy,qz,qw]`。MJCF 使用自身的四元数排列，进入模型时需要转换。编译器接受十六元素 mount，但当前单场景 builder 只接受七元素；不要把“编译通过”当作十六元素矩阵已能执行。自建矩阵消费者时明确 4×4 展平顺序并转换到已支持格式。不要将四元数数组当欧拉角，也不要通过逐项取负猜测镜像。

Quest 接收器默认原样输出 Unity 左手系（X 右、Y 上、Z 前），位姿与 21 点 landmarks 都是；Unity→机器人自身坐标系的变换由**每台机器人自己声明**，不是输入层或公共层的默认。新设备接线时，在 Quest 绑定（或 profile 的 `input_rotation_to_robot_body`）里声明 `input_basis_id: unity_left_handed_v1` 和该机器人自己的 `input_rotation`，并用测试锁定三轴映射。左手系→右手系 base 的反射必然使该矩阵行列式为 −1：它是基变换，不是姿态，控制器只把它作用于增量（`Δp_base = U·Δp_unity`、`ΔR_base = U·ΔR_unity·Uᵀ`）。旧 canonical 写法（`M = [[-1,0,0],[0,0,-1],[0,1,0]]`，`(-x_unity,-z_unity,y_unity)`）换算为 Unity 写法一律右乘：`U = A_old·M`；注意 `M·M = diag(1,−1,−1) ≠ I`，逆是 `Mᵀ`。如果某个新设备不是 Quest，而是自己约定坐标系的输入（如 glove），则不需要 `input_basis_id`，其约定写在该设备自己的描述里。

IOBT 的 hips 参考系是操作者躯干坐标，不等于机器人 body/base。重置 VR 原点、由 world 切换 body、更换手套标定或左右手切换时，必须更新输入 epoch/参考 frame、清除滤波并重新建立锚点。

`mounts`/标定进入 `geometry_hash`，但当前编译器不会自动把安装图解析成全部 IK 参数。`input_rotation`、`solver_tip_from_tool` 等要从同一标定推导并显式接线，核验 FK、TF、模型与硬件一致。只填写标定文件名不能让文件内容自动进入 hash；应把已解析数值和内容摘要放入冻结契约。

### 3.4 时间、有效性与来源

- runtime 的 deadline、lease、命令 `issued_ns/ttl_ns` 使用运行主机 `monotonic_ns`，不使用 ROS `/clock` 或手机本地时间。
- 设备时间、ROS stamp、主机接收时间、录制时间分别保留，明确 clock domain 和同步不确定度。不同主机 monotonic 不能直接相减。
- `health.sample_ns` 必须是最近一次有效采样的主机单调时间。读缓存时不能每次刷新成当前时间掩盖断流。
- 输入每次重连生成新 epoch；序号严格递增。按钮更新不能刷新另一端口陈旧 pose/landmarks 的时效。
- 来源至少区分实测、估计、命令回显、fake、sim、合成。fake 必须 `measured=false, synthetic=true`；command echo 不能冒充实际位置。
- 实测但无效的值应携带 invalid/fault；同一设备局部通道失效需要保留有效掩码。

[SampleEnvelope](../src/common/morla_core/morla_core/contracts/samples.py) 定义了较完整的样本元数据，但当前各传输/录制路径并未全面采用它。开发者必须检查这些字段是否真正经过接线并写到目标文件，不能仅因存在 dataclass 就宣称已保留。

### 3.5 控制权、停止与运行生命周期

正常顺序是编译 → 占有资源 → `configure` → 等待新鲜反馈 → `READY_DISARMED` → prepare → 显式 activate → acquire（仅登记租约）→ submit。import、目录发现、构造函数、预检和启动不得自动 HOME/使能运动。

命令只能通过公共 runtime 网关。其 envelope 包含 `session_id, producer, token, epoch, sequence, issued_ns, ttl_ns, commands`；每个 target 包含 `component_id, names, values, mode, units`。**当前 runtime 只校验急停锁存和组件是否属于本会话，不再校验 producer/token/epoch/sequence/TTL**；名称、单位、有限值由 adapter 自行处理。

- 不新增绕过网关的公开 ROS target 写入口；旧驱动应使用会话私有 topic 或等价隔离及已有 DeviceGuard。
- prepare/activate/操作可能异步返回 RUNNING；按 request_id 查询结果，区分接纳、发送、物理完成。
- prepare 不保证只是读取；现有 native bridge 的 prepare 可调用 enable。真实设备必须说明 prepare 的副作用，把它作为显式设备操作验收。
- 停止必须有设备/驱动层可核验行为，不能发送全零关节目标冒充停止。
- 断连、SDK 阻塞、部分写失败、急停后要清除旧目标并按作用范围停止。输入过期不再自动撤权。
- reset 只停止、清锁存并回到 READY_DISARMED，不恢复旧动作；重连后不得自动重放旧目标。
- 进程被杀不等于硬件停止。真实执行器需要操作者自行取得设备 watchdog/停止证据，并记录异常掉电/重连行为。
- 上游停发命令不会自动停止执行器：主机命令 watchdog 已移除，执行器保持最后目标。

当前网关只校验组件子集和 adapter 接受状态，**不是通用速度/加速度/碰撞保护器**，也不再检查名称/单位/有限值/关节位置范围。需在 controller/adapter/设备层实现并验证速率、跳变、速度、加速度和工作空间约束。descriptor 写了 `max_velocity` 不表示网关自动执行了它。

### 3.6 ROS 传输、频率与状态可观测性

默认 `runtime_node` 的私有接口展开为 `/morla_runtime/commands`、`receipts`、`health`、`state`、`operation` 和 `authority`；重命名或加 namespace 后按实际节点路径解析。commands 使用 `morla_interfaces/msg/CommandEnvelope`，operation/authority 使用对应 srv，不能向它发送旧 Profile 的 JointState 命令。

当前 runtime 命令订阅 depth=1，ROS 输入和相机订阅使用 `qos_profile_sensor_data`。新增驱动需要核对发布/订阅的 reliability、durability、history/depth 和速率，避免把 QoS 不匹配造成的无数据误判为设备掉线。厂商原始 topic 可以保留作诊断，运动写入口仍由受信 Adapter 管理。

分别记录设备采样频率、输入更新频率、controller tick、SDK 目标刷新频率、dataset_fps 和模型规划频率；它们可以不同。每层报告最后有效样本年龄、实际速率、丢包/丢帧/队列溢出、SDK 错误、控制权及停止原因。低频传感器不能通过刷新缓存时间冒充高频采样，高频输入也不能无限排队到机器人。

## 4. 组件包、注册与 Adapter 接口

### 4.1 推荐交付目录

以下为建议目录，不是当前强制路径：

```text
src/robots/<vendor>/morla_<device>/       # 执行器；输入/传感器也可在 src/common 独立包
  package.xml / setup.py / setup.cfg
  morla_<device>/
    adapter.py                          # MORLA ABI 与厂商接口转换
    driver.py                           # 有界 I/O、SDK、缓存和错误状态
    descriptor.json                     # 静态能力
  resource/morla_<device>
  resource/components                   # ament 静态 manifest 清单（若用 ament）
  config/assembly.example.yaml
  config/deployment.example.yaml
  test/                                 # 契约、映射、故障、fake/仿真回归
  README.md                             # 安装、配置、操作、限制与实测证据入口
```

模型放 `src/robot_description` 或可定位的受信安装包；现场标定、序列号、认证信息通过 Deployment 绑定，示例中使用占位符。原始数据与现场文件另行保存，不在更新代码时覆盖。

独立厂商SDK与对应ROS 2包放在同一父目录，不放入 `tools`。例如输入设备使用 `src/common/vader5_sdk/` 与 `src/common/morla_vader5_input/`，执行器使用 `src/robots/<vendor>/<device>_sdk/` 与 `src/robots/<vendor>/morla_<device>_driver/`。SDK保留自身构建、版本、许可和来源；普通Python SDK通过pip安装，并放置COLCON_IGNORE供colcon跳过。ROS驱动使用已安装SDK的公开接口，不靠临时sys.path或相对目录加载。无再分发许可时仍由部署环境单独安装，不能为满足目录布局而擅自复制原厂二进制。

现有布局尚未全部统一：CR5仅在驱动内vendor保留Dobot反馈报文布局，LoopHand在驱动内vendor保留所需SDK模块；Nero源码在 `third_party/pyAgxArm`，Astral依赖外部安装的 `astral_robot_sdk`，当前仓库不含该SDK。FR3 则在驱动 vendor 中固定了许可允许分发的完整原始 Python SDK，适配逻辑位于外部并通过子进程隔离；来源、摘要和布局取舍见 [FR3 教程](integrations/FR3_PORTING_TUTORIAL.md)。这些当前布局不能视为已符合上述同级目录约定；后续迁移应同时更新导入、安装脚本、来源记录和部署验证。

### 4.2 Descriptor 和发现

完整参照 [三自由度 descriptor](../examples/composable_plugin/descriptor.json) 与 [registry.py](../src/common/morla_core/morla_core/plugins/registry.py)。

必须落实：

1. `descriptor_version: 1`、当前 `api_version`、唯一稳定 `plugin_id`、精确 `major.minor.patch`。
2. `kind`、输出/输入端口、可选 `port_roles`（`feedback`/`command`/`preview`/`images`/`sensors`）与 `sample_fields`、关节列表、`command_modes`、限位来源；sensor/input 不需要伪造 joints。
3. `backend_variants` 分别声明 fake/sim/real 的 available、依赖和验证等级。存在 factory 不等于 real 已验收。
4. `resources` 的 session_family/sharing/stop_policy；`operations` 的 moves 与 scope。
5. `geometry` 的 frame/模型映射及标定需求；不同左右手可使用 `joint_variants`。
6. `configuration_schema` 和 defaults：支持什么参数就明确声明，推荐 `additionalProperties: false` 拒绝未知参数（已安装外部 wheel 插件会在编译阶段由 `jsonschema` 校验合并后的参数）；单位、范围、默认值有说明。
7. `web` 声明显示名、字段/连接字段/条件显隐、模板、默认绑定及可选 `per_device_work_position`；`source`、`validation_artifacts` 和版本记录。更改关节语义/顺序、坐标、单位、停止行为后更新版本和验收。

静态发现有两种方式：

- ament resource 类型 `morla_components`；resource 文件每行指向安装 prefix 内一个 manifest 的相对路径。`setup.py` 要安装 manifest 和 ament index 条目。声明使用 prefix 内的相对路径。ament symlink 安装可指回源码。wheel 使用自身安装清单约束资源归属。
- 标准 Python wheel 使用包数据中的 `morla_plugin.json` 静态索引和标准工厂 entry point。模板、模型和描述一并列为包数据。安装后由 MORLA 自动发现。安装格式和完整例子见 [组件 SDK](architecture_refactor/SDK.md) 与 [外部组件示例](../examples/external_components/README.md)。
- 目录发现只读静态数据。工厂在该组件被选中并启动时加载。外部设备可声明 `port_roles`、自定义端口名和多字段采集样本。

### 4.3 实际 Adapter ABI

权威定义：[contracts/component.py](../src/common/morla_core/morla_core/contracts/component.py)。

```text
# 接口签名示意，非可直接执行的 Python
# 模块级 factory；仅选中组件且 runtime 已持有资源锁后加载
create_adapter(instance: dict, context: dict) -> adapter

# 所有托管组件
adapter.configure(context: dict) -> None
adapter.health(now_ns: int) -> dict
adapter.close() -> None

# 提供可录制采样的组件
adapter.read(now_ns: int) -> dict

# actuator 另外实现
adapter.prepare() -> bool | dict
adapter.activate() -> bool | dict
adapter.submit(target: dict) -> dict
adapter.stop() -> bool | dict
# 可选：软暂停（保持使能与最后目标，用于 disarm/交接；未实现时退回 stop()）
adapter.release() -> bool | dict

# 可选；只实现 descriptor 声明的操作
adapter.operate(operation: str) -> bool | dict
```

factory context 含 `session_id, clock, instances, resource_root, lane_fd, diagnostics, trace_feedback, shared_device_sessions, device_session`。后续 `configure` 收到的是 `{'session_id': ..., 'instance': instance_snapshot}`，不是同一份 factory context。共享连接、clock 与诊断回调要在 factory 中妥善保留。

执行器 health/read 示例形状（值和时间来自实际缓存，不能照抄为固定常量）：

```python
health = {
    "ready": True,
    "sample_ns": last_feedback_received_monotonic_ns,
    "source": "hardware", "measured": True, "synthetic": False,
    "values": ordered_joint_positions,
}
sample = {
    **health,
    "ports": {
        "position": {"values": ordered_joint_positions, "valid": True},
        "velocity": {"values": ordered_joint_velocities, "valid": True},
    },
}
target = {
    "component_id": "arm_a",
    "names": ["joint1", "joint2", "joint3"],
    "values": [0.1, 0.2, 0.3],
    "mode": "position", "units": ["rad", "rad", "rad"],
}
```

没有测得速度就不要输出假的 velocity；异步多端口须分别保留采样时间。当前组合采集按端口 `received_ns` → 端口 `sample_ns` → 顶层 `sample_ns` 的顺序判定时效；声明 `sample_fields` 的传感器端口在 `read().ports[port_id].fields` 返回同名结构化字段，并可由组合采集直接落盘为 HDF5（`named_fields_v1`）。

`deployment_verified`、`watchdog_verified` 及同类验证声明现在只是记录字段，不再参与编译或 activate 门禁。它们仍应如实记录现场证据，但设为 true 不会放开任何检查，设为 false 也不会阻止运行；不能把字段值当作已验证事实。

实现约束：

- `health/read` 返回缓存快照并保持短时、非阻塞；SDK 访问放有界 worker/拥有的驱动进程。
- `submit` 快速校验、入队或派发，返回明确 `accepted`；失败返回 False/`accepted:false` 或抛错，不能默认成功。
- prepare/activate 失败使用明确 False 或异常；当前运行时不会把任意 `{'ok': false}` 都识别成失败。成功语义应有测试覆盖。
- `completed:false` 表示只完成派发、仍有待确认项；真实激活不能拿“已发送使能”冒充已经确认使能。
- `stop` 有界、可重复、可确认；`disarm`/交接时会优先调用可选 `release()` 实现软暂停（保持使能与最后目标，避免重力下坠），`estop`/`stop`/`reset`/故障补偿始终调用 `stop()`。停止 RPC 超过默认 1 s 预算的适配器可声明 `stop_wait_s` 延长等待；`close` 释放线程、进程、SDK 和总线，清理不确定时不得宣称资源已释放。
- 同板停止只有确实覆盖整板时才能标 `device_scoped_stop=True`，否则每个选中逻辑组件均需处理。

参考 [设备插件 native_ros.py](../src/robots/native/morla_native_bridge/morla_native_bridge/native_ros.py)、[process_executor.py](../src/common/morla_runtime/morla_runtime/process_executor.py)、[cameras.py](../src/common/morla_runtime/morla_runtime/cameras.py)。既有原生桥已下沉 morla_native_bridge 包，通过注册 adapter 工厂加载；新品牌提供自己的工厂，无需修改公共 Runtime。descriptor 本身不能替代 SDK/驱动实现。

### 4.4 三层兼容性检查

- `validate_adapter_contract(adapter, instance)`：只检查必需方法及可检查的 Python 签名，不访问硬件。
- `exercise_fake_adapter(adapter, instance)`：只允许明确 fake 的协议行为测试；不能把 real 改名 fake 后调用。
- 真实行为、停止、反馈、总线断连和重连：在对应部署环境单独验收。

CLI 见 [conformance.py](../src/common/morla_core/morla_core/plugins/conformance.py) 和 [SDK.md](architecture_refactor/SDK.md)。外部扩展方法无法 inspect signature 时会报告 `uninspectable_methods`，这不是行为已验证。

## 5. 机械臂、夹爪与灵巧手

### 5.1 机械臂接入顺序

1. 独立验证厂商 SDK 的身份读取、状态读取、错误查询、停止；记录实测反馈来源。
2. 建立 canonical 关节清单和双向映射。用单关节小幅变化核对正方向、零位、限位，禁止凭外观猜左右镜像。
3. 实现 real Adapter、资源锁、watchdog、使能和停止；先确保“只读且 disarmed”可持续工作。
4. 实现 fake；若支持 sim，提供模型及其关节/actuator 映射。不要把 fake 的目标回显称为物理仿真。
5. 验证 FK：模型多个姿态的末端与 SDK/实测对比，误差门槛由设备和任务提前规定并留记录。
6. 验证 IK：以实测状态为种子，包含不可达、限位、奇异附近、解跳变和计算超时；失败要停止本次输出并清除失效锚点。
7. 接遥操输入，验证相对控制和重锚；再接录制/回放，最后接模型。

当前 `solver_for()` 按已安装的 `morla.kinematics` entry point 选择 provider；FR3 即通过此方式复用公共控制器，并非只有 Nero/Astral 的内置分支。新机械臂也可提供自己的受信 controller 插件；若复用 `CartesianController`，solver 至少实现 `sync_state(q)`、`fk(q)`、`solve(T_target)`，并保证种子、FK、IK 的关节顺序/单位与 canonical 一致。详见 [kinematics.py](../src/common/morla_teleop/morla_teleop/kinematics.py)。

**绑定参数必须真的被 controller 读取，一次解完整位姿的 solver 须按需显式开启按拍限幅。** 2026-11-10 发现 MMK2 的 Quest 绑定声明了 `max_joint_step: 0.02`、`max_joint_velocity: 0.2`，但公共 `morla.cartesian_delta_ik` 当时未读取这两个值，导致 MMK2 整位姿 DLS 在单拍把腕部关节跳到另一个分支（实测单拍 1.5 rad）。公共 `CartesianController` 随后引入 `joint_step_cap()`；但在 2026-11-16 公共层审计（`781f2f2`，见 [MMK2 公共层审计](integrations/MMK2_SHARED_LAYER_AUDIT_2026-11-16.md)）中，为避免静默改变早已声明 `max_joint_step` 的既有 Astral/Nero 预设，`step_cap` 默认恢复为 **`False`**：`max_joint_step`/`max_joint_velocity` **声明即校验**（非法值报错），只有构造传入 `step_cap=True` 或绑定参数显式写 **`step_cap: true`**（非布尔值拒绝）时才把命令夹到 `min(max_joint_step, max_joint_velocity·dt)`，并在报告里给出 `max_joint_step_rad` / `joint_step_clamped`。移植时按以下几条自查：

- 新增的每个 binding 参数都要能用 `grep` 找到唯一消费者；需要公共控制器截断时必须同时显式配置 `step_cap: true`。没有消费者就删掉，或在 controller 里实现；留在模板里等于谎报已生效。同期清理的 `morla.scalar_map` 上的 `max_velocity`（[epg.fake.yaml](../src/common/morla_vader5_input/config/epg.fake.yaml)）属于前者。
- 只在 solver 内部限制单次迭代步长（例如“每次 ±0.1 rad”）不够：一次 `solve()` 可以迭代几十次，终点照样能跨分支。限幅必须作用在最终返回的关节向量上。
- 限幅是安全下限，不是手感参数。持续出现 `joint_step_clamped` 说明目标不可达或 `position_scale` 过大，应修目标或增益，不能靠放宽限幅掩盖。
- 如果自己的 controller 已经在出口按 `max_joint_velocity·dt` 裁剪命令（FR3/CR5/MMK2 的包装 controller 就是），构造 `CartesianController` 时保持默认或显式传 `step_cap=False`。同一条命令被裁两次会把实际速率砍半：内层种子是上一拍已裁过的命令，CR5 的集成种子回归用例复现为 0.28 而不是 0.3。
- 只有记录意义的字段（`calibration_verified` 等）要在模板注释里写明“不构成运行门禁”，避免被当成已校验。

**求解器在关节限位处要返回可行命令，不要返回 `None`。** 迭代到某个位姿容差、每轮硬夹关节范围、超时返回空的 solver，在腕部贴限位时残差不再下降，只会空转到超时，controller 丢弃该拍，操作员看到的是冻结（MMK2 整机仿真实测最长 1.86 s）。贴限位是遥操作的正常状态，正确回答是“保持当前关节并说明压力”，CR5/FR3/MMK2 实机的微分 solver 都这么做：每拍一次带阻尼的 DLS、把需求吸收在 `position_lead_*` 之内、alpha 回溯找能降低代价的步长、没有候选就保持并报告 `limit_pressure_rad`。

同理，判断输入新鲜度要用**帧到达的时间**，不是处理到该绑定时的时钟：第一帧惰性构建控制器（MuJoCo 模型约 0.34 s）会让同一帧里后面的绑定全部被判过期。`BindingEngine` 在帧进入时取一次时间传给 deadman 与 `controller.step(..., now=...)`；自带 controller 的移植如果绕过它，需要复现同样的语义。

MORLA 的笛卡尔遥操采用相对位移：首次有效输入将人手位姿与机器人实测 TCP 建锚；之后映射位移/旋转增量。松开、断连、frame/epoch 改变后重新建锚，不能把远端绝对世界位姿直接作为机器人目标。

**同理，用扳机/摇杆驱动位置执行器时也要用相对量。** `morla.scalar_map` 写的是“扳机当前指的那个绝对位置”，配上 hold deadman 后每次按下 grip 都会把关节瞬移到扳机当时的值。MMK2 整机模板的左扳机静止为 0，升降映射是 `[0.1, 0.2]`：按下 grip 后 20 ms 内升降目标就是 `0.1 m`，而厂商 URDF 的 slide 关节（origin rpy `3.1416 0 1.5708`、axis `0 0 1`）在世界里朝下，于是双臂连同躯干瞬降 10 cm，之后才开始遥操；FR3/CR5 不会突变，因为它们的位置输入走相对位移。同类输入用 `morla.scalar_anchored`：engage 时锁存实测位置与扳机值，只下发之后的变化量，松开再按重新锁存；`input_range`/`output_range` 含义不变，但 `output_range` 变成相对行程而不是绝对位置。夹爪可以继续用 `scalar_map`——开合本来就是绝对状态，按下瞬间张开几厘米是预期行为。

**旋转有三类旋钮：倍率、滤波、领先；权重不是旋钮。** 相对位移的旋转增量一直是 1:1（`target_R = U·ΔR·Uᵀ·R_anchor`），`position_scale` 只作用于平移。2026-11-10 起公共 `CartesianController` 读两个绑定参数：`rotation_scale`（默认 1，允许 `(0, 2]`，把 `ΔR` 的旋转向量乘以该系数；取 1 时走原来的矩阵乘法，数值不变）和 `smoothing_alpha`（与 FR3/CR5 相同的输入低通：位置 lerp、姿态 slerp，1=关闭）。锚点建立时滤波器从锚点姿态起步，否则按下 grip 的第一拍会把旧滤波状态当成位移。FR3/CR5 的异步 controller 在送进公共 controller 之前已经自己滤波，所以构造时传 `smooth_input=False`，否则 alpha 会被应用两次。姿态领先是 solver 参数 `rotation_lead_rad`（MMK2 默认已从 0.15 调到 0.35，与 FR3/CR5 一致；MMK2 是每臂实例参数，FR3/CR5 是绑定参数）。而姿态在误差和雅可比里的**权重**（三台机器人都是硬编码 `.3`，位置 `1.0`，同时作用于误差、Jacobian 与 alpha 回溯残差）没有 Web 参数：要改必须改代码并重测，不要把它当成可调手感旋钮。

同一控制板上的双臂、头、腰必须说明 HOME/disable/stop 的板级作用范围。只选左臂时，不得误使能或回位右臂/头/腰；未选择关节是 disabled 还是 held 需要实际证明。

### 5.2 夹爪

先确定控制量：开口宽度、单关节角、闭合比例、力或接触状态。推荐把“运动控制量”和“压力/电流/接触观测”分开端口。

比例式例子：`closure` 输入为 ratio，`position` 输出为已测闭合比例，`scalar_map` 将 trigger 范围映射到 `[0,1]`。若夹爪物理开口为 `w`，比例与宽度的转换要写明最大/最小开口、方向、非线性及饱和规则；限位和速度也要转换。

必须验证：打开/闭合方向、空行程、接触物体后的反馈、目标未到达、堵转/过流、断连停止、初始化是否夹合。不能把“发送了 0.7”直接作为“已闭合 70%”的实测状态。

现有 Astral gripper 的 real bridge 将命令角度回显转换为比例，并标 `command_echo / measured=false / ready=false`；原来的 ACTIVE 门禁已删除，这个标签现在是唯一警告，不能当作实测反馈。新增夹爪应提供真实反馈；无法提供时，需设计并验证明确的降级契约，不能沿用虚假的 measured 标记。

### 5.3 灵巧手

需要独立交付三条链：

- 硬件链：canonical 关节 ↔ SDK、限位/速度、电流/故障/停止、左右手身份。
- 重定向链：输入拓扑与局部坐标 → 人手标定/预处理 → 重定向算法 → 完整具名关节目标。
- 传感链：触觉、温度、接触、力等独立采样和有效掩码；不要默认拼进模型动作向量。

已有 XHand 为 12 关节、Wuji 为 20 关节，两者的重定向控制器已于 2026-12-17（`de4870c`）下沉至各自设备包（`morla_xhand_hand` / `morla_wuji_hand`），通过 `morla.controllers` 与 `morla.controller_dependencies` 注册；公共 [retargeting.py](../src/common/morla_teleop/morla_teleop/retargeting.py) 负责插件加载、依赖预检及兼容入口。现有重定向接受完整有限的 `21×3` 或明确展平的 63 元素输入（其中 XHand 已支持 `dexpilot`、`geort` 与 `causal_geort` 后端，并由 `outputs_hardware_index_bend` 标记避免右手二次符号翻转）。新的手不应复制这些维度，也不应复制 XHand 右手 `index_bend_sign` 等设备专用修正。

必须记录 21 点的索引语义、指序、腕局部/世界系、长度单位、人手尺度及左右手；“恰好 21 点”不等于拓扑相同。厂商只提供弯曲度时，可选择显式关节映射 controller，不能复制标量伪造完整骨架。算法若生成估计骨架，应标 estimated，并单独验证。

重定向 controller 输出 descriptor 中的完整 canonical 顺序，不包含未声明关节。滤波/上一帧优化状态（含因果时序网络状态）必须在 reset 清除。检查张手、握拳、对指、外展、左右镜像、掉点、重连和触觉有效性。参考 [retargeting.py](../src/common/morla_teleop/morla_teleop/retargeting.py) 与 [morla_xhand_hand](../src/robots/xhand/morla_xhand_hand/morla_xhand_hand/retargeting.py)。

### 5.4 仿真接入

新机器人仅放入 URDF/MJCF 不会自动加入组合仿真。需要在 descriptor 的 `geometry.simulation` 声明包资源、根子树和末端，并提供关节 `mjcf_name`。通用 [composable_scene.py](../src/common/morla_runtime/morla_runtime/composable_scene.py)（原 `src/robot_description/scripts/composable_scene.py` 保留转发入口）读取这些声明，无需新增品牌分支；移动底盘、混合控制或复杂传动可声明 `geometry.simulation.provider` 并通过 `morla.simulation_scenes` 注册整机耦合仿真场景工厂（参考 MMK2）。完整配置见 [插件声明驱动规范](integrations/PLUGIN_DRIVEN_PORTING.md)。

要求：canonical→MJCF 的 `mjcf_name` 一一对应；模型 actuator/sensor 的名称及控制单位正确；装配 mount 有实际变换；多设备进入同一场景而非各跑独立世界。惯量、碰撞、重力、接触和夹爪 mimic/tendon 关系分别验证。

FR3 的实际例子采用独立 `fr3_description` 保存 URDF/STL/MJCF，公共 builder 从 descriptor 读取受信包资源和子树/frame 声明；`fr3_mujoco_sim` 独立包与驱动内兼容 launch 复用同一场景，不复制仿真循环。完整过程和测试见 [FR3 仿真移植实例](integrations/FR3_SIMULATION.md)。独立资产包不意味着可跳过 canonical→MJCF 映射、限位和 FK 一致性验收。

现有部分 legacy mesh 关闭碰撞，自动生成的位置伺服也不代表真实设备动力学。仿真验证必须说明覆盖的是运动学、动力学还是碰撞，不能从“能动”推断所有层都成立。sim 相机缺图形环境时应报告不可用，不以 fake 图像替换。

## 6. VR、手套、手柄、手机与外骨骼

### 6.0 当前统一接线入口（2026-10-30）

新设备先提供 descriptor，再实现 `morla.ros_inputs` 的源桥与可选 `morla.processes` 采集进程工厂；Web 与无 Web 的 ControlHost 复用 BindingEngine。已有 `morla.adapters` actuator 工厂保持不变。不要为“某输入＋某机器人”再写一套目标生成逻辑。

- 源桥工厂：`factory(instance, *, clock, on_transition)`，返回 `source`、`topic`、`consume(text)->InputFrame|None`、`control_event(frame)->bool`、`actions`。source 保留连接身份与 read 生命周期。特殊 ROS 消息订阅留在设备桥内；内置兼容订阅位于 builtin_sources.py。
- 采集进程工厂：`factory(instance)->list[argv|spec]`，spec 含 argv，可选 key/env/readiness。`process_mode=auto` 有工厂则托管；external 订阅已有进程；managed 明确要求工厂。相同共享 key 必须有相同 argv/env，停止仅回收自己创建的进程。SDK 进程内连接可不创建子进程。
- 新品牌输入可使用 `morla.input.standard`：String JSON 为 `{"epoch":"connection-1","sequence":0,"frame_id":"operator","ports":{"scalar":0.5}}`。动作可带 actions（如 teleop_start/teleop_pause/record_start/record_stop），控制 host 未配置录制处理器时明确报错；不要发往旧 Profile 路由后再重复发一次。
- 标准源可提供 pose、具名 axes、scalar、joint_targets、hand_landmarks、button；descriptor 中 dim/单位/拓扑必须与实际数据一致。通用参考源 joint_targets 为6维，其他自由度应以设备描述声明，不能截断或补成6维。
- 轴端口提供 axis_names；桥/Ingress 按该顺序落盘，控制器仍使用具名映射。scalar/axes/pose 各端口独立保留 received_ns；单侧帧只处理出现的源端口，另一侧缓存不重复进入滤波/IK。
- QuestRight：right_pose/right_hold/scalar/right_landmarks；scalar 可来自扳机或裸手，pinch_range_m 声明裸手 close/open 米制范围。旧 Quest 双侧使用 left_scalar/right_scalar、left_axes/right_axes 和左右 pose/landmarks。兼容 scalar 是最近控制器事件，不用于双侧独立绑定。
- `morla.scalar_map` 做直接范围映射；`morla.pinch_filtered`、`morla.trigger_filtered` 显式提供旧自动范围、EMA、扳机曲线和输出 slew。米制夹爪与闭合比例夹爪分别配置 output_range。
- 运动学 entrypoint `morla.kinematics`：name=执行器 plugin_id，`factory(instance)->solver`，提供 sync_state/fk/solve；也可由 adapter.kinematics_provider 直接给对象。新机器人无需往公共 solver_for 增加品牌分支。

运行示例与协议见 [统一组合配置](../examples/unified_composition/README.md)，主机验收见 [U01–U08](testing/host_build_and_hardware_acceptance.md)。原始设备话题可以不同，公共目标构造只依赖标准端口/能力。

### 6.1 标准化输入与接线

权威源码：[normalized.py](../src/common/morla_input/morla_input/adapters/normalized.py)、[ros_sources.py](../src/common/morla_input/morla_input/ros_sources.py)、[controllers.py](../src/common/morla_teleop/morla_teleop/controllers.py)。

`InputFrame` 当前包含：

```python
InputFrame(
    source_id="operator_input",          # 必须等于装配中的 input instance_id
    source_epoch=current_epoch,          # 当前 Python 输入链为字符串
    sequence=sequence,                    # 每连接严格递增
    received_ns=host_receive_ns,
    frame_id="calibrated_input_frame",
    ports={
        "pose": {"position": [x, y, z], "quaternion": [qx, qy, qz, qw]},
        "deadman": pressed,              # Python bool，不能用 1.0 代替
    },
    source_time_ns=device_source_ns,
    clock_domain="device_clock",
    valid=True,
    port_metadata={
        "pose": {"received_ns": pose_receive_ns, "frame_id": "calibrated_input_frame"},
        "deadman": {"received_ns": button_receive_ns},
    },
)
```

这是形状示意；变量须由真实协议和主机接收过程生成。`InputStream.accept()` 将远端时间当元数据，主机到达时间驱动基础 watchdog；设备网关还须防止缓存积压报文被当作新鲜输入。

每个输入接入必须完成四层：

1. 设备层：HID/蓝牙/USB/UDP/TCP/SDK 的实际读取、身份选择、断流检测。
2. 标准化层：产生 InputFrame，轴/骨架/pose/按钮转换及 per-port 时间。
3. 宿主接线：把 frame 送入当前会话的 `ComposableService.ingest_frame()` 或等价受信宿主；管理 source 的 read/disconnect 生命周期。
4. 绑定层：Assembly 的 source、controller、target；最终经 runtime.submit。deadman 是输入端口，由 binding 的 `deadman` 字段声明、`BindingEngine` 执行：未按住或该端口超过 `max_age_ms`，绑定不产生目标；从按住变松开的那一帧清锚，避免重按时跳变。runtime 的授权/租约不读 deadman，也不会因此自动撤权。

只实现 `read()` 或只发 `InputEnvelope` ROS 消息不会自动驱动绑定。现有 `InputEnvelope.msg` 的 `source_epoch` 是 uint64，而 Python InputFrame 使用字符串；当前 runtime ROS bridge 未订阅 InputEnvelope。新增 ROS 输入通用桥时需显式解决类型转换、会话认证、epoch 和接线，不能直接假定两个类型等价。

deadman 的“同源、严格 True/False、先释放再按下”编译期校验已随重构删除，编译器不再拒绝跨源或非布尔声明；执行期只按 binding 声明做门控——跨源声明在本帧源不匹配，结果是该绑定永远不派发（安全失败，不是放行）。deadman 端口名不得缺失：端口不存在、为假、或超过 `max_age_ms` 都算松开。手套+脚踏、双设备组合按钮如需真正的安全联锁与撤权，仍必须自建显式聚合逻辑；binding deadman 只停止派发，不做撤权。

每只手的 grip 只是声明它的 binding 的 deadman。Web 工作站的全局 operator hold 只接受显式客户端 hold（键盘 `/operator/hold` 端点），不再镜像输入帧里的 `<side>_hold` 或 `hold_to_control`：否则按住一只手柄会打开所有 binding 的门，未被按住的那条臂会跟着自己的控制器走（2026-11-11 实测）。

### 6.2 新 controller 的接口

现有 controller 能力包括 joint jog、scalar map、笛卡尔增量 IK、手柄笛卡尔 jog、XHand/Wuji retarget。编译器中出现某 controller 名不表示运行时一定安装了实现，例如 identity 仍需实际可调用实现。

外部 controller 需要静态 `kind: controller` descriptor，`controller_types.inputs/outputs` 声明接受/输出的端口 semantic；同时安装：

```ini
[morla.controllers]
vendor.arm_pose = morla_custom_arm.controllers:create_controller
```

factory 接收 context（当前组合宿主含 instance 和 binding），返回 callable：

```text
controller(value, measured, dt, parameters) -> ordered_target_values
controller.reset()  # 有锚点/滤波/积分状态时实现
```

输出是值数组，名字/units/mode 由宿主按目标实例组装。controller 不直接调用设备、不自取控制权。新插件应明确超时、限位、空输入、不可达和重置行为；当前 built-in IK 的求解超时检查在 solve 返回后执行，无法中断卡死的 solver，阻塞算法需额外隔离。

### 6.3 其他 VR / 6DoF 追踪器

- 提供位置 m、规范化四元数 xyzw、tracking validity、handedness、参考 frame、重定位事件、抓握/保持按钮。
- 明确坐标是否来自 world、stage、local、head、hips，明确设备 recenter 后发生什么。
- 位姿与按钮分开保留时间，不能由新按钮维持旧位姿有效。
- 若同时有手骨架和控制器，应显式选择每侧来源，不能让两个源同时发布相同侧的控制流。
- 若设备同时提供头、眼、身体、腕，分别声明端口；当前 ROS 输入桥只接了 Quest 的部分腕/按钮/landmarks，其他端口要新增接线。
- 验证轴向六个方向、旋转方向、静止漂移、追踪遮挡、重定位和重连；首帧保持现有机器人姿态。

现有 Quest 协议中的 packet guard/frame latch 可以参考，但新 VR 不必冒充 Quest 文本报文；应在自己的设备适配层生成等价标准输入。

### 6.4 其他手套

骨架型手套需提供点/骨拓扑、腕局部坐标、长度单位、左右手和标定；弯曲传感器型需提供校准后的通道语义、零位/满量程、串扰及有效位，再选专用 controller。

手套没有位置追踪时，只能提供手型，不能凭空作为机械臂 6DoF 控制源。若腕姿态来自 VR/追踪器，则多源同步、frame 对齐和断连策略是接入的一部分。Wuji glove 的 ROS 输出只能在它的拓扑/预处理契约一致时复用。

### 6.5 Xbox、PS、NS、国产及通用手柄

优先统一到现有 `GamepadAdapter` 认可的 SDL `game_controller_node` 布局；不能假定普通 `joy_node`、XInput、DInput 或浏览器 Gamepad 原始索引天然一致。

当前六轴顺序固定为：`left_x, left_y, right_x, right_y, left_trigger, right_trigger`。轴须有限且在 `[-1,1]`。按钮接受 15 或 21 个；前 15 个按 `a,b,x,y,back,guide,start,left_stick,right_stick,left_shoulder,right_shoulder,dpad_up,dpad_down,dpad_left,dpad_right`，其后为 `misc1,paddle1..4,touchpad`。

- Xbox：核验摇杆 Y 正负、trigger 松开值/按下值、RB 等实际按钮映射。
- PS：将 Cross/Circle/Square/Triangle、L1/R1/L2/R2 等明确映射；触摸板、陀螺仪是额外能力，需要新增声明和读取。
- NS：A/B/X/Y 标识与物理位置的差别、单 Joy-Con 还是组合 Joy-Con、触发键是否只有数字开关，都要记录；左右 Joy-Con 聚合需要共同失联规则。
- 国产手柄：记录当前 XInput/DInput/NS/Android 模式、USB/蓝牙差异；切模式后视为布局/身份改变，重新校验。
- 其他 HID：做 VID/PID/序列号到明确布局的映射，未知布局拒绝；禁止套用“按钮 0 大概是 A”。

交付每个支持模式的中立/满量程/逐按钮实测记录，测量死区与漂移，设置回中后零输出。trigger 可能是 `[-1,1]` 或 `[0,1]`，先规范化再映射夹爪，不能直接假设松开为 0。

当前 `RosInputManager` 通过 `/joy`（可配置 input_topic）接收，不负责启动手柄驱动；`device_name/deadzone` 等 descriptor 参数也不是都已经传到实际适配器。要检查消费者是否真正读取参数，详见第 12 节。

### 6.6 手机

现有 mobile 路径提供 axes/scalar/hold-to-control，不是自动支持手机 AR 的 6DoF：

1. 组合会话中的 input 实例具备 `axes/scalar/hold_to_control` 端口。
2. 调用 `/api/v2/sessions/{session_id}/inputs/{input_id}/pair` 取得配对信息。
3. 按 [composable_api.py](../src/common/morla_web_manager/morla_web_manager/composable_api.py) 的 WebSocket 协议连接，token 认证；使用**连接返回的新 epoch**，不是缓存的旧 epoch。
4. 每次收到服务端 challenge 后，在时限内回传相同 challenge、sequence、epoch、bool hold_to_control，以及可选 scalar/axes/source_time_ns；当前服务端校验 challenge 往返不超过 250 ms。不能只周期发送不带 challenge 的 JSON。
5. 断开、退后台、熄屏、触摸取消和失焦时及时释放；主机仍须依据时效独立撤权。

axes 允许命名 `x,y,z,roll,pitch,yaw`，值范围 `[-1,1]`；scalar 同样是 `[-1,1]`，若表示夹爪应明确映射到 `[0,1]`。为完整录制 axes，建议六轴齐全，未使用轴填 0；当前 ingress 录制会跳过不完整六轴字典。

添加 AR/IMU 位置控制要新增 pose 协议、坐标/标定/漂移/重定位处理及标准输入桥，不能把角度直接塞入归一化摇杆字段。远程网络的认证和传输部署另行实现；不要把当前本机服务假定为已经具备公网遥操部署能力。

### 6.7 外骨骼、主从示教器

- 被动编码器输入：只读，提供每关节名称、单位、零点、方向、有效位。异构主从应使用具名比例/偏置/限位映射或 FK→目标 TCP→机器人 IK。
- 身体/手部外骨骼：明确操作员尺寸标定与机器人几何的区别，不按关节编号直接一对一复制；自由度不足时说明不可表达的方向。
- 主动力反馈外骨骼：额外是 actuator，需要独立的执行器资源、授权、力/速度/功率边界、停止、watchdog 和穿戴验收。`InputFeedbackProvider.feedback(event)` 只是接口声明，当前没有完整通用触觉闭环。
- 位置映射可以先使用现有 position 链；双向力反馈、力矩/阻抗和高频同步需要版本化扩展 controller、网关、Adapter、采集动作语义和训练桥。

当前 schema 能表达 velocity/effort 等名称，不代表端到端已支持这些执行模式；不能把力矩值放入 position target 或使用位置限位校验力矩。

## 7. 相机

### 7.1 可直接复用的路径

- `morla.camera.uvc`：OpenCV 工作进程采集，要求已存在的 `/dev/v4l/by-id/...`；Deployment `device_id` 必须等于该路径 basename。
- `morla.camera.ros_image`：订阅显式 image_topic；原始 Image 当前只接受 `rgb8/bgr8/mono8`，CompressedImage 只接受 JPEG/JPG。
- `morla.camera`：通过 camera_backend 选 ros_image 或 uvc。

外部厂商相机如果能通过受控驱动发布上述格式，可以复用 ROS image Adapter；否则提供专用相机 Adapter，并可在 descriptor 的 `port_roles.preview` / `port_roles.images` 声明自定义单路或多路图像端口名（Web 预览支持 `?port=<端口名>`，原默认入口读取第一个可预览端口）。厂商驱动进程的启动、身份检查、重连和退出也必须交付。

当前 RGB 采集不依赖浏览器预览。预览正常不能证明 recorder 正常；关掉预览后仍必须稳定采样。相机读取、压缩和队列必须有界，慢消费者应丢旧帧并报告，不能拖住控制线程。

### 7.2 相机输出与对齐

`read(now_ns)` 的 `ports.rgb` 提供 JPEG bytes `data`、有效性、来源、sequence 和时间；顶层提供新鲜度时间。ImageCache 拒绝源时间倒退，忽略重复源时间。图像内容要做真实解码/尺寸验收，仅有 JPEG 起止字节不等于图像完好。

接入必须记录：

- 设备序列号/USB 拓扑及 image_topic→设备的映射证据；topic 名字不是设备指纹。
- `capture.images` 的语义键，例如 `overview/left_wrist`，不使用不稳定的 video0/video1 作为场景语义。
- 宽高、通道、RGB/BGR 转换、JPEG 质量、实际帧率、丢帧与编码延迟。
- 内参、畸变、光学 frame、外参、手眼标定；安装变化更新 geometry 身份。
- 曝光时刻、驱动时间、到达时刻与时钟域；没有曝光时间时明确记录近似来源。

UVC 当前 `source_ns` 取主机完成 read 后的 monotonic，不能称为曝光硬件时间。ROS image 保留 header stamp 于相机缓存，但当前组合 Web 录制 `append_camera(label,jpeg,timestamp)` 不完整传递缓存里的全部 source_ns/fingerprint 元数据；需要严格相机同步的数据集必须先扩展接线并检查 HDF5，不能只在 Adapter 中添加字段。

### 7.3 深度、双目、红外、热成像、事件相机

现有 RGB/JPEG 链不能直接承载这些物理量。

- 双目分别声明 left/right 图像、外参和同步关系；不能仅水平拼接后不记录来源。
- 深度应保留深度单位、scale、无效值/置信度和无损数组，不能转 JPEG 后当原始深度。
- 红外/热成像需保留位深、温度/辐射/原始计数语义；可另生成 RGB 预览，但预览不是测量数据。
- 点云/事件流通常可变长，需要新 codec、schema、writer、对齐/导出和读取链；现有固定 shape tensor 不能未经设计容纳。
- 深度/RGB 对齐、硬件 trigger、时钟同步、标定都需要实际 SDK/驱动支持和数据证据。

先选择“仅辅助落盘”或“进入模型观测”；后者还须补模型数据加载、normalization、ModelManifest、训练和推理验证。

## 8. 通用传感器、USB 脚踏板与操作事件

### 8.1 通用传感器

固定维度数值传感器可提供 `kind: sensor`、输出 numeric ports 及 read；用 `capture.sensors` 保存带 shape/dtype/valid 的张量，用 `capture.auxiliary` 保存不进入模型的普通流。

- 六维力/力矩：推荐 force `[Fx,Fy,Fz]` N 与 torque `[Tx,Ty,Tz]` 明确单位的两个端口；标出坐标、零偏、载荷补偿和校准。不要用单一 `unit: N` 描述混合六维量。
- IMU：加速度、角速度、姿态分开；说明重力是否扣除、rad/s 与 deg/s、机体轴及协方差/置信度。
- 触觉阵列：逐指/逐点/逐轴顺序、shape、单位、无效通道及温度有效位独立。XHand 历史形状只是该设备的契约，不能用于其他手。
- 数字开关/接近传感器：bool、事件边沿、去抖、采样时间、断线状态；“没收到”不等于 False。
- 编码器：计数转角度/位移比例、零点、环绕与多圈；掉电后绝对位置是否仍可信。

参考 [codecs.py](../src/common/morla_data_collect/morla_data_collect/codecs.py) 的 numeric/tensor_sensor 和 `sensor_fields()`。固定形状的多字段传感器（如压力阵列加温度、或显式声明的逐点掩码）可在端口 descriptor 声明 `sample_fields`（编译自动标记 `codec: named_fields_v1`），并在 `read().ports[port_id].fields` 返回同名字段；当前组合 Web `capture_tick` 已支持将其直接按字段、类型、形状与单位写入 HDF5（标量 `valid` 可省略并继承端口有效性）。未声明 `sample_fields` 的传感器继续沿用 `values + 标量 valid` 路径。

### 8.2 脚踏和离散操作入口

当前实现见 [pedal.py](../src/common/morla_operator_control/morla_operator_control/pedal.py)、[commands.py](../src/common/morla_operator_control/morla_operator_control/commands.py) 与 [operator_control.md](operator_control.md)。

现有 USB 脚踏使用显式 `/dev/input/by-id/...-event-kbd`，不扫描全部键盘。F13 默认切换跟随，F14 切换录制，F15 长踩 1.5 秒后释放丢弃；EV_KEY value=2 自动重复忽略，启动/重连已按下时需先释放。断开已连接踏板会发送暂停跟随请求。

新开关设备只控制旧操作路由时，可生成：

```python
import json
from morla_operator_control.commands import request
payload = json.dumps(request("record_start", "custom_pedal"))
# 发布为 std_msgs/msg/String 到 /morla/operator/command
```

请求包含 version/request_id/source/command/sent_at；sent_at 是主机 Unix 秒，**与 runtime 命令 monotonic ns 不同**。当前请求仅接受约两秒内的时间，重复 request_id 去重。结果从 `/morla/operator/events` 关联，submitted 不等于完成；保存/丢弃按实际段号和最终回执验收。

新增映射必须说明短按、长按、释放、重复、抖动、启动按住、热插拔和队列溢出行为。优先生成明确 start/stop，而不是网络重试会翻转的 toggle。丢弃等有副作用操作须保留 request_id、当前段身份及已有确认语义。

### 8.3 接到新组合会话时还缺什么

现有 operator router 调用旧 `/morla/control/*` 与 `/data_collect/control`，并未自动对接 `/api/v2` 的 ComposableService。新设备若要操作组合会话，必须新增明确的会话路由桥：

1. 核对 active session_id 和会话类型，不能同时转发给新旧两套系统。
2. 将 pause/stop/release 映射到该会话的 runtime 撤权或操作；录制调用当前会话 recorder。
3. 为 start 定义显式激活与 deadman 的关系；不把脚踏按钮直接变成不受约束的 activate。
4. 按 request_id 关联操作终态/录制落盘状态，正确返回失败或不支持。
5. pause/resume/discard 等旧能力在新 Web API 没有等价入口时，先补语义与测试，不静默当成功。

如果踏板作为持续 deadman，走第 6.1 节的输入及多源聚合契约；如果记录模拟压力，走 sensor 端口。软件脚踏暂停不等于独立硬件急停。

## 9. 数据、训练、推理与回放

### 9.1 先冻结再录制

Assembly `capture` 明确声明：

- `state`：模型观测，允许 position、velocity 等不同输出；排列由显式列表决定。
- `action`：动作端口及顺序；需要完整对应可写实例的 canonical 目标。
- `images`：数据集语义键 → 相机端口。
- `sensors`：独立结构化传感器；`auxiliary`：辅助输入/诊断流，不自动变成学习特征。
- dataset_fps、action_source、hold_frames、max_gap_ms 等对齐要求。

例如三关节臂的位置+速度是 6 维 state，位置动作只有 3 维；增加脚踏事件不应无故改变模型特征。采集过程中不能更改关节顺序、相机语义或标定后继续写同一冻结 episode。

raw 各流有独立时间轴，不能按第 N 行直接配图像和关节。先验证时钟与来源，再使用 pipeline 对齐；state/action/camera/传感器掩码和控制事件必须同步保留。离线 repair 处理工作副本，不能覆盖原始证据。

### 9.2 动作标签与实际完成

请求动作、获授权动作、派发动作、实测后继状态是不同数据。当前组合 Web 的 capture_command 记录网关已接纳并派发的命令，不能称为物理执行完成。

SchemaV3 接受多种 action_source 字符串，但必须检查实际生产者和导出链是否支持。新路径优先验证已有 command/dispatched 行为；不能仅把配置改成 requested/authorized 就认为中间过程已采集。next_state 需有可匹配的 measured position，且要说明它与命令监督的差异。

原始数据中应保留：冻结 resolved、组件/部署/模型版本、事件、来源/valid、丢帧/队列溢出、缺流和失败状态。检查实际 HDF5/meta 内容；当前通路未完整落盘的字段要补齐后再声明支持。

### 9.3 哈希与模型契约

- `assembly_hash`：装配源配置身份；`deployment_hash`：部署源配置身份。
- `feature_contract_hash`：有序 state/action 特征与相机数据键等；实例/端口/单位/语义变化会改变它。
- `geometry_hash`：非 input 实例的 joints/geometry、mounts 和 Deployment calibrations；外部文件内容必须显式纳入才能被追踪。
- `input_mapping_hash`：当前对 bindings 求摘要，**不是全部输入固件/参数/标定的完整摘要**；输入实例参数变化还需检查 assembly/resolved/插件版本。
- `resolved_hash`：冻结快照；运行前 `verify_resolved()` 对 trusted catalog 重新编译验证。

更换输入且模型特征不变，可以保持 feature 身份；换 TCP、手型/关节语义、相机安装、模型槽位和归一化不能假定兼容。SchemaV2 与 V3 的 layout/schema hash 定义不同，禁止直接互认；旧数据通过显式 `to_v3` 保留来源。

训练交付 TrainingSpec，模型交付 ModelManifest：后端 revision、数据指纹、特征、geometry_hash、normalization_hash、checkpoint_hash、camera_map、capacity 与验证状态。模型容量按实际 state/action 检查，不靠静默截断/补零。相机映射方向是“模型槽位 → 数据集键”，必须一一覆盖。

当前策略/遥操主要执行绝对位置目标。新力矩、速度、阻抗、深度/触觉观测接入时，除了硬件适配，还需修改相应动作语义、特征装配、模型输入输出、网关验证和回放。真实 loader、短程训练、checkpoint 加载和预测需各自验证；stub/fake 成功不等于模型已可部署。

## 10. 配置与离线接入样例

### 10.1 可编译的 fake 装配

以下完整 YAML 使用已内置组件，可保存为 `/tmp/morla_integration_example.yaml` 验证。它展示独立 state/action、输入绑定、相机和传感器布局；**fake input 不会自己采集实体手柄**，命令输入还需第 6 节宿主接线。

```yaml
assembly_version: 1
assembly_id: integration_example
revision: 1
instances:
  arm:
    plugin: morla.fake.arm
    version: '1.0.0'
    backend: fake
  pad:
    plugin: morla.fake.input
    version: '1.0.0'
    backend: fake
  camera:
    plugin: morla.fake.camera
    version: '1.0.0'
    backend: fake
  force:
    plugin: morla.fake.sensor
    version: '1.0.0'
    backend: fake
bindings:
  - id: pad_arm
    source: pad.axes
    target: arm.position_target
    controller: morla.joint_jog
    deadman: pad.right_shoulder
    parameters:
      axes_map: [left_x, left_y, right_x, right_y, null, null, null]
      speed: 0.10
capture:
  state: [arm.position, arm.velocity]
  action: [arm.position_target]
  images:
    overview: camera.rgb
  sensors: [force.values]
  auxiliary: [pad.axes]
  dataset_fps: 30
  action_source: command
  hold_frames: 0
  max_gap_ms: 100
```

编译预期：state_dim=14、action_dim=7、相机键 overview、sensor_key=force__values。这是协议样例，不是任何实机限位或控制速度建议。

在已安装/source MORLA、具备配置依赖的环境执行：

```bash
python -m morla_core.composition.cli validate /tmp/morla_integration_example.yaml
python -m morla_core.composition.cli compile /tmp/morla_integration_example.yaml \
  --output /tmp/morla_integration_resolved.json
python -m morla_runtime.cli /tmp/morla_integration_resolved.json --preflight
# 仅对上面的全 fake 样例：启动 disarmed 后退出，不调用 activate
python -m morla_runtime.cli /tmp/morla_integration_resolved.json --once
```

自定义三关节组件从 `examples/composable_plugin` 起步，先注册静态 descriptor，再实现选中后加载的 factory。未安装示例组件前不能直接让默认 catalog 识别 `lab.reference.arm`；隔离验证可使用 `Catalog.register()`，正式运行要验证安装发现。

### 10.2 真实设备 Deployment 模板

以下仅为字段模板，`arm_a` 必须与自己的 Assembly 对应；插件配置 schema 也必须声明示例中的参数。禁止把占位符当真实部署启动。

```yaml
deployment_version: 1
deployment_id: bench_a
instances:
  arm_a:
    backend: real
    device_id: REPLACE_WITH_VERIFIED_SERIAL
    session_id: vendor_board_a
    resource_key: 'can:bench_a:device_a'
    resources: ['can:bench_a:device_a']
    parameters:
      can_channel: can0
      side: left
    verified: false
    stop_verified: false
calibrations: {}
metadata:
  acceptance_record: 'REPLACE_WITH_EVIDENCE_REFERENCE'
```

最初 verified/stop_verified 均为 false；取得对应安装、反馈、停止证据后，才更新指定实例。顶层 `verified` 不代替实例验证。`address/serial/bus/secret_ref` 等元数据字段存在，不代表所有 Adapter 都会使用；驱动实际读取的字段必须核对。

安装关系写入 Assembly `mounts`，完整校准值/摘要写 Deployment `calibrations`；例如连接器和 TCP 不是同一点时分别建模，不能用默认 identity 省略未知偏置。

## 11. 验收步骤和完成条件

### 11.1 分阶段执行

1. **静态/纯逻辑**：descriptor 发现、参数 schema、编译与哈希稳定、禁未知字段、重复资源拒绝、错维度/单位/关节/端口拒绝。导入与编译无硬件副作用。
2. **fake 协议闭环**：configure→health/read→prepare→activate→授权→submit→stop→close；全链路来源明确为 fake。验证外部插件安装后能被默认 catalog、运行时和组合 Web 看见。
3. **输入独立验收**：不用电机，显示并记录各轴/按钮/pose/骨架，测试重连、长按、旧包、乱序、丢包、frame 变化、手机后台和 per-port 过期。
4. **模型/仿真**：具名映射、FK/IK、安装/TCP、左右手、场景一致性、相机渲染；明确未验证的动力学/碰撞范围。
5. **ROS/目标主机**：Humble colcon/IDL/C++ 构建、真实 message/QoS、所有权锁和进程回收；安装 SDK 后再做真实只读反馈。
6. **实机有限动作**：设备停止先验收；逐关节低幅受限动作、方向/零位、跟踪误差、停止时延、丢线/进程退出/总线故障。数值阈值按设备任务先规定，不能拿 fake 默认范围作硬件依据。
7. **遥操整链**：端口/单位、重锚、模式切换、部分帧与停止清理；按当前代码分别记录输入时效和设备检查。deadman 首次释放、全局过期撤权、人工/策略互斥已不属于统一网关承诺，不得据旧用例标 PASS。
8. **数据闭环**：录制一段→检查 raw 与 meta→align→validate→导出→目标 loader 读取。核对 names/units/图像颜色、时间偏差、来源、掩码和动作标签；缺必需流应失败。
9. **模型/回放**：冻结契约握手、过期模型/动作拒绝、容量和 camera_map、短时回放/推理；具体模型/设备组合另附结果。
10. **稳定性和交付**：重启恢复、带宽/CPU/内存/队列、实际 p50/p95/p99 延迟、超时/丢帧计数；按发布门槛做长稳（现有重构规格要求 8 小时），归档日志与未完成项。

### 11.2 必测反例

- 两个实例占同一物理资源；新旧入口同时启动；SDK 子进程退出后锁/设备是否仍占有。
- 重复组件 ID、装配外组件、只到一半的多组件写入、急停锁存期间提交、reset 后未激活即提交。旧 session/token/epoch、重复序号、过期/未来命令已不再是拒绝路径，记 NOT_APPLICABLE，不要当作通过项。
- 关节乱序/漏项/重复、单位错误、NaN/Inf、超范围、目标突变、错误模式。
- 绑定参数声明了却没有消费者（`max_joint_step`、`max_joint_velocity`，或 `morla.scalar_map` 上的 `max_velocity`），以及整位姿 solver 单拍跳到别的关节分支；用 `joint_step_clamped` 和相邻两拍的关节差核对，而不是只看模板里的数值。
- health 不更新、源时间倒退、设备时钟重置、SDK 长阻塞、stop 未确认、迟到 enable。
- 启动时按钮已经按下、deadman 释放丢失、pose 冻结但按钮持续更新、重连复用旧锚点。
- 手柄切模式、Joy-Con 一半断开、手套掉关键点、VR recenter、手机退后台。
- 相机换 USB 口/重插/序号改变、错 topic、重复 stamp、坏 JPEG、缺帧、分辨率被驱动拒绝。
- sensor mask 局部失效、传感器量程溢出、整型截断、required sensor 无样本。
- 数据盘满、writer 异常、缓冲溢出、停止录制时队列未排空、保存失败却返回成功。

### 11.3 可复用验证入口

在合适的隔离 Python 环境准备依赖，参考 `dependencies/composable-test.txt`；不要在 ROS 系统环境里盲装/升级整份离线测试依赖。真实 ROS 构建使用与 Humble 匹配的系统 Python。

```bash
bash scripts/test_composable.sh --layer pure
bash scripts/test_composable.sh --layer fake
bash scripts/test_composable.sh --layer external
bash scripts/test_composable.sh --layer web
bash scripts/test_composable.sh --layer learning
# 有 MuJoCo/模型/渲染条件时
bash scripts/test_composable.sh --layer sim
# 校验已发现模型目录（URDF/MJCF）
python3 -m morla_runtime.cli --models
# 在对应 ROS Humble 环境，使用项目构建/ROS 验证脚本
bash scripts/build.sh --mode symlink
bash scripts/test_ros.sh
```

分层测试存在重叠，不把各历史数字相加充当唯一用例数。插件自己的测试加入对应测试层；文档/配置小改动只执行相关检查，不必无理由启动实机。

完成状态逐项填 `PASS / FAIL / NOT_RUN / BLOCKED_ENV`，同时写命令、版本、设备、结果文件。只有已有证据的层才能标 PASS；“能编译”“fake 通过”“sim 可运行”均不等于“实机可用”。

## 12. 已知接线限制与扩展位置

以下是对本文基线源码的核对结果，后续接入必须逐项判断是否涉及。它们不是要求所有设备一次性补完全部功能。

1. **输入与执行器工厂分工。** 组合 Web 仍用 InputIngressAdapter 接收标准帧，输入扩展使用 morla.ros_inputs 和可选 morla.processes，不用 morla.adapters 替换监听器。无 Web ControlHost 走同一 BindingEngine。
2. **输入进程已支持托管。** connect_inputs 使用 ProcessSupervisor，Quest/QuestRight、SDL gamepad/Xbox、Vader 已注册工厂。fake Quest/SDL 不启动实体采集；真实输入＋fake 机器人须将输入单独绑定为 real 并提供 device_id。其他厂商需交付自己的桥/进程工厂；旧话题或 source_namespace 不会凭元数据自动重映射。
3. **元数据参数不保证生效。** 当前旧SDL GamepadAdapter分支默认deadzone=0.08，兼容归一化器仍使用默认阈值；新 SDL 进程工厂已将实例 deadzone/device_name 传给采集节点，两个阈值与最终参数须分别核验；Vader插件使用自己冻结的输入参数传入公共归一化器；BindingController 默认 250 ms；CR5 VR 接入时已将 binding.max_age_ms 接入组合宿主。runtime 默认反馈新鲜度为 500 ms，不能假定端口 max_age_ms 自动改变它。按现场需求补接并做参数生效测试，不直接修改冻结 snapshot 绕过校验。
4. **插件预检仅提供元数据结论。** 外部插件（含通过 wheel 安装的 `plugin_distribution` 与直连 TCP/串口设备）预检会检查已安装的 adapter entry point、声明的仿真模型/场景 provider 引用，但不加载插件代码、不探测实体设备，报告 `dependencies_unchecked`。输入 descriptor 的 real available 也不能当作完整输入可用性判断。安装后应验证实际加载、依赖和设备反馈，更不能靠改 backend=fake 绕过。
5. **资源声明与实际锁需核验。** 编译器检查 resources 列表；当前 RuntimeSession.start 主要按 DeviceSession.resource_key 获取设备锁，并持有独占 host lane。一个插件涉及多个物理资源时要核实实际覆盖，不能只写 resources 列表就宣称全部锁住。主机锁也不能替代远端控制器/其他主机的访问协调。
6. **IK 与仿真分开接入。** IK 支持 `morla.kinematics` 工厂或 adapter 提供对象；Nero/Astral/CR5/FR3/MMK2 已注册。设备描述符可声明 MJCF 所在的资源包、包内路径、根坐标系和关节映射（独立描述包另通过 `morla_models` 注册 `models.json`），整机耦合仿真可声明 `geometry.simulation.provider` 并注册 `morla.simulation_scenes`。安装 URDF 后仍需分别声明求解器与仿真能力。
7. **安装图不自动生成全部控制参数。** geometry_hash、mounts、calibrations 会冻结，但 IK 参数推导和现场验证仍需完成。七/十六元素数据通过编译不等于安装物理正确。
8. **通用力控/触觉闭环尚未完成。** 组合宿主发 position，编译器 capture action 主要生成 absolute_position/closure_ratio（以及速度端口的 `velocity`，但公共策略执行器尚不支持速度动作），当前回退后的网关不统一执行关节单位/位置范围校验，设备 adapter 的实际检查须分别记录。新增模式应贯穿完整链路，不能只增加 command_modes。
9. **同步与控制组仍有限。** 当前编译只支持 best_effort 和 stop_group；runtime 只有一份主要 lease，故障停止可能覆盖整会话执行器。当前回退后不再按 health 过期自动执行 group-stop；capture 的 required 标志不能当成运行时故障隔离策略。不能宣称多独立操作者并行控制或严格跨设备同步；控制组与部分失效实际作用域需要验收。
10. **部分复杂数据元数据未全面贯通。** 固定形状多字段传感器已可通过 `sample_fields`（`named_fields_v1`）贯通至 HDF5，但相机源时间（如 ROS header stamp 完整透传）、输入 frame/source time、变长流（点云/事件流）与 `requested`/`authorized` 动作标签仍需逐路径检查。Web capture 按 dataset_fps 轮询 latest cache，高频采样若要原速保存，需要单独有界采样写入链，不能把 1 kHz 传感器误称为已 1 kHz 录制。
11. **操作事件仍需新旧桥接。** 现有 pedal/router 不是组合 runtime 的默认操作源。旧 pause/resume/discard 与新采集 API 不能未经设计直接对照；详见第 8.3 节。
12. **真实部署与模型验收未由重构软件回归证明。** ROS 构建、实体设备、训练/模型、长稳及最终发布门禁以证据为准；特别保留 Astral gripper 回显限制。

新增品牌优先在独立包、静态 descriptor、外部 adapter/controller 中扩展。确实触及上述公共能力时，修改最小必要公共层，补覆盖该能力的回归，并更新本节。不要在 Web、数采、策略等多个包反复添加同一品牌判断。

## 13. 每次接入的交付模板

目标主机编译、安装、ROS fake与逐设备真机验收按[主机测试手册](testing/host_build_and_hardware_acceptance.md)执行，使用[报告模板](testing/host_acceptance_report_template.md)留证；该手册区分当前已验证与待执行范围，不代替本指南的接入接口要求。

已按本指南独立接入：[Vader 5 Pro 输入](integrations/vader5.md)、[Jodell EPG50-060](integrations/epg50_060.md)、[CR5](integrations/cr5.md)（含 [右手柄/右手 VR 链路](integrations/cr5_vr.md)）、[Aero Hand Open](integrations/loophand.md)（与 CR5 的 [组合示例](../examples/cr5_loophand/README.md) 仅引用两包组件）、[FAIRINO FR3](integrations/fr3.md)（含 [移植教程](integrations/FR3_PORTING_TUTORIAL.md) 与 [独立仿真](integrations/FR3_SIMULATION.md)）、[AIRBOT MMK2](integrations/MMK2_SDK_DRIVER.md)（含 [整机仿真](integrations/MMK2_SIMULATION.md)）；独立 Python wheel 四设备参考样例见 [examples/external_components](../examples/external_components/README.md)。各设备实机验收状态与只读/停止/watchdog 限制均以对应接入记录为准。

建议每台/类新设备在 `docs/integrations/<device>.md` 留下以下记录；该目录是建议交付位置，按实际项目组织创建。

```markdown
# <设备/版本> 接入记录

## 基线与范围
- MORLA commit：
- 本指南版本/日期：
- 设备型号/固件/SDK/OS/ROS：
- plugin_id / plugin_version / instance_id：
- 支持能力与不支持能力：
- fake / sim / real 各自验证状态：

## 接口契约
- descriptor、adapter、controller、模型文件位置：
- 端口、名称顺序、shape/dtype、单位、语义、采样频率：
- canonical↔SDK↔模型的名称、符号、比例、零位：
- base/flange/TCP/input/optical frame 和变换方向：
- 时间戳/时钟同步/有效掩码/来源：
- command/feedback/stop/enable/错误处理的实际行为：

## 部署与接线
- 稳定设备身份、资源锁、共享 DeviceSession、未选关节策略：
- Assembly / Deployment / 标定及摘要：
- 参数消费者及生效证据：
- 启动/停止/重连/操作和输入宿主：
- Web、无 Web、旧 Profile 分别支持哪些路径：

## 数据与模型
- state/action 名称与维度，images/sensors/auxiliary：
- action_source、dataset_fps、对齐及时间误差门槛：
- frozen resolved 与哈希、实际 raw/meta 检查结果：
- 导出/loader/回放/模型握手与验证结果：

## 验收与交付
- 每项 PASS/FAIL/NOT_RUN/BLOCKED_ENV、日志/数据路径：
- 实机停止/断连/重连、零位/TCP、控制范围证据：
- 延迟/丢帧/长期运行结果、限制与未完成工作：
- 安装与运行步骤、回退步骤、维护者：
```

交付时同时提供可安装插件包、可编译 Assembly、脱敏 Deployment、所需模型/标定格式、测试与证据、操作说明及本指南涉及部分的更新。后续接入以“本指南要求 + 当时源码契约 + 本设备验收记录”共同作为依据。

## 机器人描述包与模型查询

把 URDF、MJCF、网格、模型生成器及来源记录放在设备自己的描述包。独立 ROS 描述包安装 `models.json`，并在 ament 索引 `morla_models` 下以包名注册该文件的包内相对路径。清单每项包含 `model_id`、`format` 和 `path`，可声明 `sha256`、`side` 和关联的 `plugins`。参考 [FR3 清单](../src/robots/fairino/fr3_description/models.json)。同一个设备的 URDF 和 MJCF 可以共用模型 ID，通过格式区分。

Python wheel 可在现有静态组件描述符中通过 `geometry.simulation` 或 `geometry.kinematics` 声明资源包名和相对路径，模型文件随 wheel 安装。仿真装配从描述符读取根坐标系和关节映射。支持的后端由插件声明，预检在设备连接前验证仿真模型引用。参考 [外部 wheel 示例](../examples/external_components/README.md)。

```bash
morla-runtime --models --model-plugin morla.fairino.fr3 --model-format mjcf
morla-runtime --models --model-package cr5_description --model-id cr5_arm
```

旧 Profile 与 `package://robot_description/` 继续由兼容包提供原有文件视图。修改设备资产时，应在所属描述包内更新模型及摘要。几何或关节契约变化需要按设备版本发布。见 [机器人接入与模型资产统一计划](architecture_refactor/ROBOT_DESCRIPTION_UNIFICATION_PLAN.md)。

## 本文核验记录

本文根据 `b91211a` 工作区的 compiler、runtime、输入、controller/IK/retarget、相机、脚踏路由、录制、学习及组合 Web 代码交叉核对。2026-10-28 使用本机已有 Python 3.13.5 离线环境完成：

- 从本文提取 fake YAML，实际调用 validate/compile CLI、verify_resolved；确认 state_dim=14、action_dim=7、overview 相机与 force__values 传感器。
- 使用临时锁目录执行全 fake preflight、disarmed 启动、prepare、activate、授权、命令提交、重复命令拒绝、stop 与资源释放。
- 现有三自由度参考插件的 descriptor/assembly 编译、结构 ABI 与 fake 行为符合性通过。
- 本文手柄绑定的释放→按下→joint jog 数值验证通过。
- 两个 YAML 块解析、可解析 Python 示例语法和 28 个本地源码/文档链接存在性检查通过；Deployment 占位模板未作为真实部署运行。

本文不改变设备运行逻辑；没有连接实机、执行 ROS 构建或证明真实模型效果。

2026-12-29 根据当前 `5d5f914` 源码再次核对：同步 `CartesianController.step_cap` 默认关闭（`781f2f2`）、外部 wheel 参数 schema 校验与 `sample_fields` / `port_roles` 多路相机采集（`8a01053`）、Web 诊断默认摘要模式与 `cadence_probe` 默认关闭（`87e87f2` / `781f2f2`）、`adapter.release()` 与 `stop_wait_s`、以及独立描述包 `morla_models` / `morla_runtime.composable_scene` / 下沉手部重定向（`de4870c`–`9dd1cd3`）。本次仅做文档对齐，不改变任何设备验收结论。

## 公共运行诊断补充（2026-11-02，2026-11-18 更新）

按公共 Runtime / BindingEngine 接入的设备自动获得按次运行诊断日志，不依赖 recorder，也不应在各品牌驱动复制一套基础日志。Adapter 可选使用上下文 `diagnostics` / `trace_feedback`，控制插件可选提供 `diagnostics()` / `last_report`；异步插件通过 `set_trace_context` 与 `set_diagnostic_sink` 保留实际输入关联并上报完成结果。自 2026-11-18（`87e87f2`）起，Web 新会话默认采用 `diagnostic_mode='summary'`（记录启停、控制权切换、故障与设备健康变化，跳过逐帧快照和成功回执），可在「会话与诊断 → 日志文件配置」按需切换为按秒采样、逐帧排障或关闭（直接 `RuntimeSession` 默认仍为 `full`）；详见 [公共遥操诊断日志](integrations/COMMON_TELEOP_DIAGNOSTICS_2026-11-02.md) 与 [Web 诊断变更](integrations/CHANGE_LOG_WEB_DIAGNOSTICS_2026-11-18.md)。另 `morla_core.cadence_probe` 默认关闭，仅在显式设置 `MORLA_CADENCE_PROBE=1` 时写入节拍统计。日志写入失败不得改变已有运动许可。

## 公共工作站操作输入补充（2026-11-02）

离散操作应进入工作站 operator/action 接口，复用已有的接管/交还、录制、丢弃和工作位协调，不在设备驱动中重复实现、不同时转发旧 Profile router。独立 ControlHost 可通过可选 operator_action 回调委托宿主协调器；基础回调不冒充完整策略/采集管理器。按住使能必须保留原始采样时间、释放状态和连接身份，不能靠持续更新缓存时间延长许可。Quest/Vader/键盘当前默认映射和接口见 [统一操作说明](integrations/UNIFIED_WORKSTATION_OPERATORS_2026-11-02.md)。

## 公共工作站重锚确认补充（2026-11-02）

有状态控制插件应提供 `reanchor(value, measured, parameters)`，返回 `{"acknowledged": true}` 表示已完成初始化；异步插件必须等自己的工作线程完成，不能把排队/缓存结果当作 ACK。已知同步映射可声明 `synchronous_reanchor=True`，初始化候选只用于验证，不下发。待提交控制器与当前控制器隔离，全部确认后才安装；失败或退役后迟到结果不可获得控制权。设备 activate 必须确认完成，只有 DISPATCHED 不足以提交 HUMAN。未来设备沿用同一公共协议，不加品牌分支；验收至少覆盖部分成功、超时、取消、换输入 epoch、回滚和交还暂停恢复。详见 [HITL 对齐说明](integrations/WORKSTATION_HITL_ASTRAL_ALIGNMENT_2026-11-02.md)。
