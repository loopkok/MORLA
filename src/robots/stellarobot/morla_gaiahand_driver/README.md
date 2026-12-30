# GaiaHand 20

一个实例对应一只手。左右手分别选择 `parameters.side`，使用独立的设备锁和串口。主动关节按拇指 4 个、食指至小指各 3 个排列。位置和速度使用 rad、rad/s。四个被动 DIP 由 URDF mimic 或 MJCF equality 驱动。

## 离线使用

在已加载 MORLA 的 ROS 2 Humble 工作区构建两个包，并重新加载工作区。下列命令从仓库根目录运行。

```bash
colcon build --symlink-install --packages-up-to gaiahand_description morla_gaiahand_driver
source install/setup.bash
cfg=src/robots/stellarobot/morla_gaiahand_driver/config
python3 -m morla_runtime.cli --models --model-plugin morla.stellarobot.gaiahand20
python3 -m morla_core.composition.cli compile "$cfg/assembly.dual.fake.yaml" --output /tmp/gaia.json
python3 -m morla_core.plugins.conformance "$cfg/assembly.dual.fake.yaml" --instance left_hand --exercise-fake
python3 -m morla_core.plugins.conformance "$cfg/assembly.dual.fake.yaml" --instance right_hand --exercise-fake
ros2 launch morla_gaiahand_driver gaiahand_driver.launch.py resolved_path:=/tmp/gaia.json
```

单独对一只手运行时，从装配副本移除另一侧的实例、挂载、采集引用和绑定，再编译。源码发现只需要把各包加入 PYTHONPATH。未安装入口点时 Runtime 使用通用 FakeAdapter。要测试具名重排、限位和限步，需安装驱动包或直接用包内工厂。

- Web 预设由 [config/descriptors.json](config/descriptors.json) 提供：
  - `gaiahand-dual-fake`（[assembly.dual.fake.yaml](config/assembly.dual.fake.yaml)）与 `gaiahand-dual-quest-fake`（[assembly.dual.quest.fake.yaml](config/assembly.dual.quest.fake.yaml)）：双手 Fake 联调与数采验证。Fake 遥测为合成数据，state/action 各 32 维，温度、电压、在线标志与 FSM 写入 sensors。
  - `gaiahand-right-quest-sim`（[assembly.right.quest.sim.yaml](config/assembly.right.quest.sim.yaml)）：单右手 Quest MuJoCo 仿真遥操预设。`quest` 默认 `backend: fake`（离线/无头显可直接启动，连接 Quest 3 时在 Web 切为 `real`），`right_hand` 使用 `sim` 后端并附带 `scene_camera` 场景预览。
  - `gaiahand-right-quest-real`（[assembly.right.quest.real.yaml](config/assembly.right.quest.real.yaml)）与配套 CLI 部署示例 [deployment.right.quest.real.yaml](config/deployment.right.quest.real.yaml)：单右手 Quest 真机遥操预设，预填 `quest`（`real`、`tcp_wired` 端口 `8000`，无线可切为 `udp`）与 `right_hand` SLCAN 参数（`move_speed: 0.5`）。Web 加载模板后会重置 `deployment`，启动前请在 Web 界面为 `right_hand`（及 `quest`）填入/选择对应的 `device_id`。
- `assembly.dual.sim.yaml` 需要 MuJoCo。仿真只采集关节状态和命令，未模拟电机遥测。法兰变换是示例值。网格碰撞关闭，控制器参数仅供仿真。
- Quest 需要 dex-retargeting、torch、six、PyYAML。离线测试用 dex-retargeting 0.5.0。输入为 21 个 Unity 腕部局部坐标点，单位 m。默认反射 X 后以腕至中指为 +Z，由食指和小指确定横轴，左手食指在 −Y。可在绑定参数中用行优先的 9 个数指定完整 input_basis。两侧 hold 独立，加载求解器期间过期的输入会被丢弃。真实佩戴方向和指尖尺度尚待标定。

## 实体只读审计

目标为 Ubuntu 22.04 x86_64、Python 3.10。核对 PROVENANCE.json 中 SHA-256 后，从厂商目录安装，不打包 SDK 二进制。

```bash
/usr/bin/python3 -m pip install ./handsdk-1.1.1-cp310-cp310-manylinux_2_35_x86_64.whl
```

核对手端 SN、转换器序列号、固件和板型。使用系统 udev 创建的 /dev/serial/by-id 路径，确认操作员具备 dialout 权限。自定义 udev 规则应限定到实际适配器，例如 `SUBSYSTEM=="tty", ENV{ID_SERIAL_SHORT}=="实际序列号", GROUP="dialout", MODE="0660"`。禁止自动扫描和共用串口。部署副本中 device_id、serial: 后缀及 port 文件名使用相同的实际 by-id 名称。Web 中 device_id 与 by-id 文件名一致时可留空 resource_key，编译器会统一添加 serial: 前缀。模板保留未验收标记。

只读脚本应独占端口，与运行中的 MORLA 会话互斥。示例用带主板串口。无主板按实物选择 --no-has-main-board 和 230400，SLCAN 用 --connection-mode slcan --has-main-board，并核对 TTY、仲裁及数据速率。500000 需要固件依据。

```bash
ros2 run morla_gaiahand_driver gaiahand_audit --side left --port "/dev/serial/by-id/$LEFT_ID" --connection-mode serial --baudrate 921600 --has-main-board --samples 100 > left-audit.jsonl
```

脚本输出 SDK 原始限位、与模型的差值、逐帧反馈和耗时。脚本按采样尝试次数结束，超时和无效帧写入错误记录，全部失败或发现电机离线时报错。驱动按手指 ID 1 至 5 展开 4、3、3、3、3 个位置和速度，缺失、None、非有限值或长度错误会撤销当前反馈的有效性。后台线程继续轮询，得到完整新帧后恢复。

全电机状态最多查询 4 Hz，单独记录时间戳，超过 500 ms 失效。仅返回布尔值时，health 提供 online 掩码，不写缺少温度、电压和 FSM 的遥测帧。位置反馈目标频率为 50 Hz。SDK 调用在同一线程串行进行，慢查询仍会延迟位置采样。motor_status_timeout_s 默认 0.1 秒，上限 0.4 秒。需要在台架核对实际频率、超时、内部缓存和两实例线程安全。

**实体适配器默认只读。** 缺少台架验收记录时，驱动拒绝使能、运动和回零。只读会话的停止、重置、急停和正常清理均不向设备发送控制码，软件急停只锁存 MORLA 状态，不能用作实体急停。启用运动前须按移植计划完成方向、限位、使能残留目标、软暂停、急停、看门狗和断连验收，并核对电机状态。

## 运动控制验收

驱动从运行用户的 `~/.config/morla/gaiahand20/<by-id文件名>.json` 加载单手台架记录。必须绑定实际 `port`、`side`、`motor_firmware` 和 `evidence`，给出 16 个 `signs`、`offsets_rad` 以及实测的 `enabled_fsm`、`disabled_fsm`。`enable_safe`、`stop_verified`、`watchdog_verified`、`feedback_verified` 均需有对应的台架证据。`home_verified` 单独控制显式回零。可选字段 `enable_state_feedback`（默认 `true`）在显式设为 `false` 时允许不区分 FSM 状态的固件运行并如实上报 `motor_enabled_verified=False` 与 `physical_stop_verified=False`；可选 `feedback_tolerance_rad`（默认 `0.02`）允许有限的零位传感器抖动，同时所有下发目标与使能前保持位仍严格限幅在 URDF 关节边界内。Web 验收勾选无法替代这些记录。

当前 robot 主机右手 `v1.4.5` 已实测确认：全 16 电机异步使能完成耗时约 `1.09–1.11 s`，随后稳定报告 `enabled_fsm = 7`，急停与失能在 `< 20 ms` 内回到 `disabled_fsm = 0`（含 16 电机轮询总耗时约 `82.5–112 ms`）。使能前会以当前实测限幅关节角覆盖板端残留目标以防重使能突跳；主机断流不自动卸力（`supports_watchdog = False`），软暂停保持目标，硬停清除目标并执行急停。详见[台架记录](../../../../docs/integrations/gaiahand20.md)与[2026-12-30 真机与 Web 预设日志](../../../../docs/integrations/GAIAHAND20_REAL_HAND_AND_WEB_2026-12-30.md)。
