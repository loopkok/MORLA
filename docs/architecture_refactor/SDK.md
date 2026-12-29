# MORLA 可组合组件接入 SDK

完整设备移植流程、各类设备的对齐要求、当前接线限制及验收模板见 [设备移植与接入指南](../device_integration_guide.md)。本文保留简明 ABI 参考。

本接口以实际测试代码为准：纯配置入口位于 `morla_core.composition`，适配 ABI 位于 `morla_core.contracts.component`。`schema.py` 的旧 v2 身份保持不变；新系统使用 `SchemaV3`。

## 一、组件包最小内容

1. 提供静态 descriptor，声明版本、kind、端口方向/语义/维度/单位、具名关节/限位、配置 schema、后端、物理会话共享方式与停止行为。参考 `examples/composable_plugin/descriptor.json` 的三自由度组件。该样例限位与反馈来自 fake，仅用于协议集成。
2. 提供选中后才加载的 adapter factory；参考 `examples/composable_plugin/adapter.py`。不要在模块 import、目录发现或构造函数里 enable/home。
3. 为真实组件提供模型、显式 canonical→driver/MJCF 名称映射、安装/TCP 标定与部署验收证据。已有 Nero/XHand/Wuji 的描述保留原 YAML 限位来源；Astral 的旧声明限位仍标注未做现场确认。
4. 各能力实现自己需要的方法。sensor 不必实现 submit/home；输入设备采样与 robot actuator 相互独立。引入新物理能力需要版本化契约扩展。

## 二、静态发现与选中后加载

目录发现支持 ament resource 类型 `morla_components`。resource 内容每行是 prefix 内的 manifest 相对路径；绝对路径、路径穿越和逃逸 symlink 拒绝。

纯 Python 插件可用标准 wheel 安装。把静态 `morla_plugin.json` 和描述文件放在同一个 Python 包内，通过 `package-data` 一起构建。MORLA 从 wheel 安装清单读取索引，发现时不会导入组件模块。

```json
{
  "version": 1,
  "resource_package": "morla_example_components",
  "manifests": ["descriptors.json"]
}
```

`resource_package` 供描述中的 `web.templates[].package` 和 `geometry.simulation.package` 引用。模板与模型路径相对于索引所在目录，且文件必须由该 wheel 安装。Python 工厂使用标准 entry point 格式，Adapter 名称为 `plugin_id:backend`。例如 `example.external.arm:fake = morla_example_components:adapter`。wheel 描述只匹配同一分发包提供的 Adapter。既有配置仍可通过 ament 发现。旧 `morla.component_manifests` 的手写路径元数据保留读取兼容。

目录的 `diagnostics` 返回安装来源和错误详情。歧义组件身份不能被选中，其他身份继续可用。每个 wheel 使用独立的 `resource_package`。示例以常规 wheel 安装验收，editable 开发可先使用 ament 或构建 wheel。

完整的外部夹爪、机械臂、样本传感器与双路相机见 [外部组件示例](../../examples/external_components/README.md)。

`default_catalog()` 自动发现安装的静态 manifest。`Catalog.register()` 可用于隔离测试；Web 与 runtime 必须使用同一 trusted catalog。盲接回归在 `integration_repros.py::test_ir07_installed_blind_arm_web_gateway_recording_canary` 中创建独立分发元数据，实际完成自动发现、编译、启动、网关与落盘。

## 三、实际 adapter ABI

factory：`factory(instance: dict, context: AdapterFactoryContext) -> adapter`。

factory context 的字段如下：

- `session_id`：本次会话唯一身份。
- `clock`：返回 host monotonic 纳秒的函数；deadline/TTL 使用它。
- `resource_root`、`lane_fd`：runtime 已持有的主机资源锁上下文。
- `diagnostics`、`trace_feedback`：可选公共诊断回调，用于记录组件自定义诊断事件与反馈追踪。
- `shared_device_sessions`：当前装配内共享物理会话对象缓存；由同一 trusted 组件族协调使用。
- `instances`：本会话全部已解析实例的 detached mapping，用于共享物理设备的具名作用范围和单次连接。第三方 adapter 可忽略。
- `device_session`：编译快照中该实例对应的 DeviceSession 描述；包含 session_id、device_id、resources、部署参数及逻辑实例列表。

runtime 随后调用 `configure({'session_id': ..., 'instance': instance_snapshot})`，不是把 factory context 再原样传入。factory 可保留已分配的共享物理会话引用。

所有托管 adapter：

```python
configure(context: dict) -> None
health(now_ns: int) -> dict
close() -> None
```

actuator 另外实现：

```python
prepare() -> bool | dict
activate() -> bool | dict
submit(target: dict) -> dict
stop() -> bool | dict
# 可选：软暂停（disarm/控制权交接时优先调用，保持使能与最后目标，未实现时退回 stop()）
release() -> bool | dict
```

公共网关校验急停锁存与组件归属后，`submit` 收到单个 target，键为 `component_id / names / values / mode / units`（当前网关不再统一拦截旧 session/token/epoch/TTL 或关节单位/位置范围，名称、单位、有限值与限位由 controller/adapter 自行检查）。`activate` 没有 permit 参数；授权只由公共 runtime 生成并校验。不要在 adapter 内另造一个接收任意公开 ROS target 的写入口。

读取能力提供 `read(now_ns: int) -> dict`；可选操作能力提供 `operate(operation: str) -> bool | dict`，只允许 descriptor 声明的动作；停止 RPC 慢于默认 1 s 预算的执行器可声明可选属性 `stop_wait_s` 延长停止等待。操作幂等、取消状态、超时由 runtime 管理；不可中断 SDK 必须有独立停止/设备 watchdog 证据。

`health` 至少返回 `ready / sample_ns / source / measured / synthetic`；actuator 返回具名顺序对应的 `values`。read 返回 `ports[port_id]`，样本含 `values` 或 JPEG `data`、源时间/有效性/来源。`fake` 不能标 measured；缓存 command echo 不能标实际反馈。传感器与图像原 payload 通过专用流落盘。

### 端口角色和结构化样本

描述可在 `port_roles` 声明 `feedback` 和 `command` 端口，以及 `preview`、`images`、`sensors` 端口数组。采集的显式选择优先；空列表表示关闭默认选择。位置型 Adapter 仍通过 `health().values` 提供与 canonical joints 一致的反馈顺序，并通过 `read().ports` 返回具名端口值。JPEG 相机预览可通过 `?port=wide` 选择端口。原单相机 URL 默认读取第一个可预览端口。

非图像输出可声明 `sample_fields`。每个字段声明固定 `shape`、`dtype` 和可选 `unit`，标量使用空 shape。录制时在 `read().ports[port_id].fields` 返回同名字段，在端口样本提供 `sample_ns` 与有效性。标量 `valid` 可省略并继承端口有效性。需要特定形状的有效性掩码时，在声明与样本中显式提供。配置使用 `capture.sensors` 选择独立传感器流。模型观测维度仍由 `capture.state` 定义。

## 四、符合性测试

`morla_core.plugins.conformance.validate_adapter_contract(adapter,instance)` 检查必需方法和可调用签名，不调用任何方法、不打开设备。对于缺少 Python signature 的扩展方法，报告 `uninspectable_methods`，不能宣称已验证行为。

`exercise_fake_adapter(adapter,instance)` 执行 configure、health、prepare/activate、单次 submit、stop、close，仅接受明确 fake adapter/instance。real/sim 的行为测试在独立部署环境执行，不能用此 harness 自动触发设备。

独立运行：`python -m morla_core.plugins.conformance assembly.yaml --instance custom_arm --exercise-fake`。CLI 拒绝任何包含非 fake 后端的装配，使用 runtime 申请资源锁后只加载该装配选中的已安装 adapter；不从 Assembly 解析代码路径。

必测负例：急停锁存期间提交、重复或装配外组件、部分写失败、reset 后未激活即提交、缺关节/错单位/非有限值、资源重复占用、断连停止、软暂停（`release`）与硬停（`stop`）边界、非预期作用范围、SDK 阻塞与旧 writer 旁路。（旧 session/token/epoch、重复序号与过期 TTL 的网关拒绝门禁已移除，不再作为当前网关必测拒绝项，见 [设备接入指南 §11.2](../device_integration_guide.md)。）新真实部署必须有 feedback、stop/watchdog、安装/工具/载荷和选中关节作用范围记录。

## 五、控制器、重定向与仿真/模型扩展

安装的控制器通过 `morla.controllers` entrypoint 注册；name 是 descriptor 的 controller plugin ID。factory `factory(context: dict) -> callable`，callable 签名 `(value, measured, dt, parameters) -> ordered targets`，有内部滤波时提供 `reset()`，有状态控制器另可提供 `reanchor(value, measured, parameters) -> {'acknowledged': True}`。可选依赖探针通过同名 `morla.controller_dependencies` entrypoint 注册（源码态未安装时也支持包根目录 `controller_entry_points.json`）。`install_controller_plugin` 仅加载所选 name；静态 descriptor 的 `controller_types` 定义源/目标能力。

既有 XHand/Wuji 重定向已下沉至各自设备包（`morla_xhand_hand`、`morla_wuji_hand`），通过上述 `morla.controllers` 与 `morla.controller_dependencies` 注册；`install_retargeting(registry, instance)` 保留为按手部实例查找唯一重定向桥的兼容入口。其中 XHand 除原 DexPilot 外已支持 `geort` 与 `causal_geort` 后端；输入必须是完整 21×3（或明确 63 元素）有限骨架，输出完整 12/20 个具名关节，不通过复制标量假造手型。可选依赖或安装模型缺失时 preflight 明确 unavailable；stub 数学回归不等同真实手 SDK 已验收。

- **独立描述包模型目录**：ROS 描述包通过 `ament_index` 的 `morla_models` 注册 `models.json`（含 `model_id`、`format`、`path`、`sha256`/`side`/`plugins`），由 `morla-runtime --models` 汇总；wheel 插件则在 descriptor 的 `geometry.simulation` / `geometry.kinematics` 声明包内相对路径。
- **整机耦合仿真场景**：移动底盘或复杂传动可在 descriptor 声明 `geometry.simulation.provider`，并在 `morla.simulation_scenes` 注册同名工厂 `factory(runtime) -> {instance_id: adapter}`；普通固定机械臂/末端直接使用公共 `morla_runtime.composable_scene`。

## 六、编译与数据身份

`compile_system(assembly,deployment=None,registry=None)` 纯逻辑返回 detached JSON snapshot，不启动设备；已安装外部 wheel 插件（含 `plugin_distribution`）声明 `configuration_schema` 时会在编译阶段执行 `jsonschema` 参数校验。`verify_resolved(snapshot,registry=None)` 仍作为独立校验函数保留，用于跨信任边界核对快照 hash 与 trusted catalog 重新编译结果；注意当前 `RuntimeSession` 加载快照时不会自动调用 `verify_resolved`（详见 `src/common/morla_runtime/README.md`）。运行/采集使用同一快照；旧数据通过显式 `to_v3` 转换保留来源版本/hash。

Schema v3 独立保存 state/action 布局、任意相机数据键、raw auxiliary 与 sensor_specs。修改输入而模型特征不变时，feature_contract_hash 保持；几何/标定内容变化更新 geometry_hash；输入映射另有 input_mapping_hash。相机模型槽位映射、归一化、feature 名称/单位/语义都必须通过学习握手。

## 七、异步笛卡尔 controller 扩展示例

CR5 的 `morla.cr5.cartesian_delta` 通过同一 morla.controllers 机制注册，静态 controller descriptor 随编译锁文件冻结。组合宿主在显式激活前加载所选 controller，factory context 除 instance/binding 外可包含 `clock` 和 Adapter 可选的只读 `kinematics_provider`；未提供该能力的 Adapter 不受影响。CR5 当前改用独立 URDF / Pinocchio 本地求解器，不使用该可选 provider，也不回退控制器内置 IK。

controller 的 `reset()` 必须隔离迟到的异步结果；持有线程的 controller 实现 `close()`，宿主在会话退出时回收。绑定的 max_age_ms 已传给 BindingController。参考 [CR5 VR 操作与实现](../integrations/cr5_vr.md)，该例不能替代其他设备自己的运动学和实机验收。

可选 controller 标记 `requires_fresh_input=True` 时，宿主在激活前及 ACTIVE 的人工控制/等待阶段调用 BindingController.input_fresh，检查源、位姿和 bool deadman 的独立时效；缺输入不会先使能再等命令。原 controller 默认不启用该附加要求，CR5 真实 VR 后端显式启用。


### 可插拔ROS输入源

输入设备可注册 `morla.ros_inputs` entry point（名称为plugin_id）。RosInputManager只加载当前选中的factory，传入instance、clock与on_transition；返回bridge包含source（InputStream）、topic、consume(JSON)、actions及control_event(frame)。订阅器将所有有效帧交给input_event观察/操作，再按control_event派发运动；未知旧会话、断连或坏包撤销旧输入权。Vader实现位于morla_vader5_input，不在公共宿主硬编码品牌。

动作名复用teleop_start/teleop_pause/record_start/record_stop，另有estop；组合Service调用现有生命周期/数采API并以输入epoch/sequence去重，不能再同时转发旧Profile操作话题。动作回执不等于硬件完成；新设备必须给出按钮冲突与启动已按住处理策略。

InputFrame.synthetic用于明确fake源，InputIngressAdapter保留标量与向量端口的来源时间；录制按钮边沿另存事件。scalar_map可连接一维joint_targets并可用max_velocity（目标单位/秒）限速，多关节不允许标量误连。已有不传max_velocity的映射行为保持。


## 八、统一路径补充（2026-10-30）

原生设备启动桥已迁入 src/robots/native/morla_native_bridge，采用正常 morla.adapters 工厂注册；部署旧原生设备需安装该包。公共 Runtime 不再根据品牌生成驱动计划。自定义插件无须修改此包。

输入采用 morla.ros_inputs 桥与 morla.processes 采集进程工厂。标准意图入口、进程模式和无 Web ControlHost 见 examples/unified_composition/README.md。Web 与 ROS/CLI 使用相同 BindingEngine；相同绑定源端口的缓存样本不会因其他事件再次滤波。

morla.pinch_filtered / morla.trigger_filtered 支持旧 pinch 自动范围、EMA、扳机死区/gamma、输出比例变化率处理。通过 output_range 映射到任意单自由度单位；这些是显式选择的信号处理器，morla.scalar_map 的直接映射行为不变。独立运动学通过 morla.kinematics 的 plugin_id entrypoint 或 adapter.kinematics_provider 提供。

运动学 entrypoint factory(instance) 返回 sync_state(q)/fk(q)/solve(T) 对象；adapter.kinematics_provider 如提供，须直接为该对象（不是未调用的工厂）。Pinch 信号处理的数值 trace 与安装验证见 reviews/UNIFIED_FINAL_REVIEW.md。
