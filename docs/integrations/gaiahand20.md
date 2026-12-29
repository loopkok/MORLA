# GaiaHand 20 接入记录

基于 MORLA `f71acc5`，2026-12-29 在 macOS arm64 进行离线验证。对应[移植计划](GAIAHAND20_INTEGRATION_PLAN.md)。[驱动说明](../../src/robots/stellarobot/morla_gaiahand_driver/README.md)包含安装、启动、只读审计及设备绑定步骤。

**可用范围为 Fake、MuJoCo 和合成 Quest 输入。实体后端拒绝使能、运动与回零。** 本次未连接实体手，未改变固件或设备配置。未验证硬件停止语义。只读会话的停止、重置、急停和清理均不下发控制码，无法代替实体急停。

## 设备与数据契约

- 厂商为星际光年，型号 GaiaHand 20，SDK 型号键 gaia20。驱动包 morla_gaiahand_driver，模型包 gaiahand_description。执行器为 `morla.stellarobot.gaiahand20@1.0.0`，控制器为 `morla.stellarobot.gaiahand20.retarget@1.0.0`。
- left_hand 和 right_hand 独立实例，每只手使用独占的 `serial:<by-id 文件名>`。真实设备 SN、固件版本和端口待登记。[部署示例](../../src/robots/stellarobot/morla_gaiahand_driver/config/deployment.dual.real.example.yaml)与 Quest 装配配套，保留占位符和未验收标记。
- 主动关节按 thumb、index、middle、ring、little 顺序排列，分组维数为 4、3、3、3、3。控制与反馈均使用 rad，速度使用 rad/s。四个从动远节按对应第三关节的角度联动。左右手分别采用对应模型限位。SDK 顺序、正号和零偏均待实测，尤其是食指和无名指侧摆。
- 底座 +Z 指向四指，+X 指向屈曲方向。左手食指靠 −Y，右手靠 +Y。Quest 绑定使用 unity_left_handed_v1，首次加载时可能丢弃超过时限的帧。手腕安装变换必须另行标定。
- 反馈用主机单调时钟读取起始时刻，默认最长 500 ms。丢失位置或速度、非有限数、状态表不完整、单电机离线会撤销当前帧有效性，后台继续轮询。电机状态独立计时，最多 4 Hz。仅有布尔在线状态时不写电机遥测。SDK 是否返回旧缓存、线程安全和原生调用超时上界尚未验证。当前没有自动重连或重放。
- 支持串口和带主板 SLCAN 的参数传递。SDK 单独安装，目标为 Ubuntu 22.04 x86_64、Humble、Python 3.10、handsdk 1.1.1。详见 [SDK 摘要](../../src/robots/stellarobot/morla_gaiahand_driver/PROVENANCE.json)。未打包厂商 wheel 或共享库。对外分发前需确认模型及 SDK 授权。

## 验收工作单

| 阶段 | 状态 | 范围和证据 |
|---|---|---|
| M0 | PASS | 四条模型记录，目录诊断为空。三份装配编译通过。临时安装 Python 驱动 wheel 后左右手分别通过 conformance。Web API 能列出组件并加载两个预设。见 [驱动测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_driver.py) 和 [场景与数据测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_scene_and_data.py)。 |
| M1 离线 | PASS | SDK 替身覆盖左右帧键、状态表重排、非有限数、离线、过期、缺帧、禁运动和关闭不回零。冲突资源编译拒绝，缺少 hand 时预检报告缺失。 |
| M1 实体 | BLOCKED_ENV | 当前系统缺少对应的厂商二进制和实体手。未核实设备身份、采样率、拔线、故障码、滤波、阻塞、跨实例干扰、触觉选配与板端看门狗。 |
| M2 | BLOCKED_ENV | 已提供 ROS 2 launch 和公共 ros_bridge 入口。当前无 colcon 和 Humble DDS 环境。未运行两种 colcon 安装或实体闭环。真实 prepare 仅检查新鲜反馈，不写滤波。使能确认、真实限步写入、带使能保持和显式回零待 M1 后实现。 |
| M3 离线 | PASS | [重定向测试](../../src/robots/stellarobot/morla_gaiahand_driver/test/test_gaiahand_retargeting.py)使用 dex-retargeting 0.5.0 与 Torch，覆盖左、右合成张手、握拳、外展、对捏、异常骨架、独立 hold 和 epoch 重置。真实佩戴和指尖视觉对齐未测。 |
| M4 离线 | PASS | 91 帧 Fake 数据经 HDF5、align、validate、LeRobot 导出、PyArrow 回读。state 和 action 各 32 维，温度、电压、在线和 FSM 独立保存。未验证现场断流落盘、实体回放或外部训练程序。 |
| M5 | PASS | [模型测试](../../src/robots/stellarobot/gaiahand_description/test/test_gaiahand_description.py)每侧 8 组姿态比较全部连杆 FK。两手同场 40 关节、32 执行器、8 条约束。运动学回放、Nero 法兰挂载和 500 步物理跟随通过。碰撞关闭，未校准力学和伺服参数。 |
| M6 | NOT_RUN | 未做真实 Quest、实体单手和双手、整机联调、急停后恢复、8 小时长稳。 |

## 模型复现

原厂两份 URDF 摘要与计划一致。保留 42 个原始 STL，仅修复右手原始全零惯量张量。右手小指第一节的 CSV 给出全零，而 URDF 有效，保留 URDF 值。补齐零限值，按 STL 局部 +X 包围盒端面估算指尖。两侧 CAD 质量和尺寸差异保留。详见[来源与摘要](../../src/robots/stellarobot/gaiahand_description/PROVENANCE.json)。

从仓库根目录运行，生成依赖 NumPy、SciPy、MuJoCo。更新原始模型后需同时核对描述文件中的关节名、顺序和限位。

```bash
models=src/robots/stellarobot/gaiahand_description
python3 "$models/scripts/patch_gaiahand_urdf.py" ../星际光年/03.URDF
python3 "$models/scripts/make_gaiahand_mjcf.py"
```

## 复测

在已加载 MORLA 包的 Python 环境运行。数据测试需要 h5py、PyArrow 和 OpenCV，Web 测试需要 FastAPI TestClient。检查 pytest 的跳过项，尤其是实际求解器。

```bash
python3 -m pytest -q src/robots/stellarobot src/common/morla_runtime/test/test_passive_joint_scene.py
python3 -m pytest -q src/common/morla_runtime/test/test_sim_modes.py src/common/morla_runtime/test/test_sim_mujoco.py
bash scripts/test_composable.sh --layer pure
```

本次修复通过统一脚本的 GaiaHand 定向回归。pure 覆盖按手指分组的 SDK 帧、超时恢复、在线掩码、Web 默认资源锁、RuntimeSession 退出不发控制码和旧版求解器重建。sim 覆盖双手模型、挂载与联动，fake 和 web 覆盖数据及预设。Python 3.12 临时环境另跑全部 7 项重定向测试通过，包含需要 Torch 的 3 项。GitHub CI 已加入两个包的 regular 与 symlink 构建和资源检查，本机未运行 ROS 2 安装验收。
