# MORLA robot platform

[Quest 3 双手录制与 XHand / Gaia Hand 20 离线评估](docs/bimanual.md) · Record a guided pilot, evaluate hand pairings on the same human motion, and replay the resulting kinematics in MuJoCo without starting robot drivers.

Robot-owned Web presets, controller capabilities, forms and shared simulation assets now use [declarative plugin metadata](docs/integrations/PLUGIN_DRIVEN_PORTING.md). Existing configurations need a newly compiled revision after this descriptor upgrade.

## Current composable path — 2026-12-29 working tree

The shared input → BindingEngine/ControlHost → actuator adapter path is implemented for configurable input, arm/dual-arm, whole-body, and end-effector composition. Native Nero/Astral/XHand/Wuji ROS bridges install as `morla_native_bridge` plugins; device IK uses registered `morla.kinematics` providers; standalone third-party plugins install as standard Python wheels (`morla_plugin.json`) with `port_roles`, multi-port camera preview, and `sample_fields` HDF5 capture; and robot descriptors, hand retargeters, and URDF/MJCF assets live in each robot's own component/description packages (`morla_models` / `models.json`, 37 registered models queryable via `morla-runtime --models`, with the common MuJoCo scene builder in `morla_runtime/composable_scene.py`). Input processes use `auto` / `managed` / `external`, with per-side ports and shared process/session ownership. Legacy Profile/piano workflows remain separate compatibility paths.

Start with the [composition examples](examples/unified_composition/README.md), [standalone external wheel example](examples/external_components/README.md), [integration guide](docs/device_integration_guide.md), and [host tests U01–U08](docs/testing/host_build_and_hardware_acceptance.md). Recent software evidence covers `pure` **420 passed / 3 skipped** (Linux `ec1126c`; full matrix on `de4870c`: `pure` 416 / 3 skipped, `fake` 39, `external` 1, `sim` 26, `web` 21, `learning` 9, Web `test:workcell` 48 + Vite build 88 modules) plus `xhand_retargeting` **71 passed** (`9dd1cd3`); offline/simulation passes do not certify physical-hardware acceptance. See [unified status](docs/architecture_refactor/UNIFIED_IMPLEMENTATION.md), [external plugin implementation](docs/architecture_refactor/EXTERNAL_COMPONENT_IMPLEMENTATION_2026-11-18.md), [robot description unification](docs/architecture_refactor/ROBOT_DESCRIPTION_IMPLEMENTATION_2026-12-17.md), and [CHANGELOG](CHANGELOG.md).

**Open UR11:** Web stop closes its input manager; the headless ROS runtime stop service currently stops actuators only, with input cleanup on host exit. Test both moments separately. Unverified physical-device matrices remain tracked per device. Commit and push receipts are recorded in `docs/architecture_refactor/PUSH_LOG_UNIFIED_2026-10-30.md` and subsequent dated logs under `docs/architecture_refactor/` and `docs/integrations/`.

## Earlier integration records

2026-10-27 用户曲谱归档与三仓库提交说明见[详细日志](docs/piano/DEBUG_LOG_2026-10-27.md)。本体本轮仅文档更新，现场标定和Web曲谱库仍需独立备份。

2026-10-23 钢琴调速、曲谱与双仓库更新说明见[本轮详细日志](docs/piano/DEBUG_LOG_2026-10-23.md)。包含本次软件复验、历史现场证据与未完成验收边界。

MORLA is the unified ROS 2 Humble workspace for Astral, Nero, Wuji Hand, and XHand. The software migration through P10 is complete: common input, profile-driven robot assembly, description assets, collection/pipeline, policy/replay/HITL, and Web operation/monitoring are integrated. Hardware and deployed-model acceptance is tracked separately as P11; no software simulation result implies real-hardware acceptance. See [`docs/migration_progress.md`](docs/migration_progress.md) for evidence and remaining deployment conditions, [`docs/MIGRATION_PLAN.md`](docs/MIGRATION_PLAN.md) for contracts, and [`docs/SOURCE_BASELINE.json`](docs/SOURCE_BASELINE.json) for upstream provenance.

## Workspace layout

Recent Nero/XHand piano integration changes are recorded in [CHANGELOG](CHANGELOG.md) and the [2026-10-20—22 piano debugging log](docs/piano/DEBUG_LOG_2026-10-20_22.md). The independent engine lives in sibling `MORLA-piano`; deployed calibration data is stored separately in `.morla_piano/`. See the log for current behavior, parameter snapshots and hardware-validation limits.

Single-operator voice (host/Quest microphone), existing controller buttons, and USB pedal inputs share the operator command router. See [operator control](docs/operator_control.md) for setup, commands, and the Quest Windows build workflow.

- `src/common/`: shared core/composition (`morla_core`), runtime/scene builder (`morla_runtime`), input (`morla_input`, `morla_vader5_input`), teleop, collection, policy, web management, operator control, and bringup packages.
- `src/robots/`: device-owned driver, teleop, description (`models.json`), and sim packages grouped by vendor/platform: `airbot/` (MMK2), `astral/`, `dobot/` (CR5), `fairino/` (FR3), `jodell/` (EPG50-060), `loophand/`, `native/` (`morla_native_bridge`), `nero/`, `stellarobot/` (GaiaHand 20), `wuji/`, and `xhand/`.
- `src/robot_description/`: legacy `package://robot_description/` compatibility view, asset manifest checker (`check_assets.py`), and `composable_scene.py` forwarding entry (primary assets live in each robot's own `*_description` package).
- `examples/external_components/`: buildable standalone Python wheel plugin reference (arm, metric gripper, multi-field sensor, dual-port camera).
- `tools/legacy/`: archived utilities excluded from ROS package discovery.
- `docs/legacy/astral/`: original Astral workspace entry documents for reference.

## Build

Use the system Python that matches ROS 2 Humble; do not build ROS packages under a conda Python. From the SDK root:

```bash
cd MORLA
bash scripts/build.sh --mode symlink
source install/setup.bash
python3 -m morla_core.profile validate-all
```

The reusable checks are `scripts/test_composable.sh` (`--layer pure|fake|external|sim|web|learning`),
`scripts/test_ros.sh`, `scripts/test_offline.sh`,
`scripts/test_policy.sh`, `scripts/test_sim_integration.sh`, and
`scripts/test_astral_sim_integration.sh`, plus `python3 -m morla_runtime.cli --models` for the static model catalog. Simulation checks write synthetic
raw and exported data under `/tmp` by default; set `MORLA_TEST_OUTPUT_ROOT` or
`MORLA_ASTRAL_TEST_OUTPUT_ROOT` to choose another empty directory.

For new robots, hands, input devices, cameras, and sensors, start with the
[device integration guide](docs/device_integration_guide.md), [component SDK](docs/architecture_refactor/SDK.md), and [standalone wheel example](examples/external_components/README.md). They document the
post-refactor interfaces, coordinate/time/data contracts, required implementation
work, and acceptance checklist against the actual code.
For a step-by-step team example, use the [FR3 porting tutorial](docs/integrations/FR3_PORTING_TUTORIAL.md) and [new-robot worksheet](docs/integrations/ROBOT_PORTING_WORKSHEET.md).
The [AIRBOT MMK2 integration](docs/integrations/MMK2_SDK_DRIVER.md) and
[whole-body MuJoCo simulation](docs/integrations/MMK2_SIMULATION.md) add an
independent SDK driver, `morla.simulation_scenes` provider, anchored scalar
control, and bounded IK (read-only/offline verified; physical acceptance
remains pending).
XHand dual-hand retargeting adds pure-PyTorch bundled `geort` and
`causal_geort` (V4-Full bidirectional privileged distillation) backends
alongside `dexpilot` in `morla_xhand_hand` / `xhand_retargeting`; see
[V3.7 integration log](docs/integrations/XHAND_CAUSAL_GEORT_IMPLEMENTATION_2026-12-22.md)
and [V4-Full report](docs/integrations/XHAND_V4_PRIVILEGED_DISTILLATION_PROTOTYPE_AND_PLAN_2026-12-26.md).
The [Stellarobot GaiaHand 20 integration](docs/integrations/gaiahand20.md)
adds independent left/right description (`gaiahand_description`) and driver/retargeting (`morla_gaiahand_driver`) packages with passive-DIP MuJoCo mimic support, Quest DexPilot retargeting, HDF5/LeRobot capture, and a read-only `handsdk` audit boundary; see the [integration plan](docs/integrations/GAIAHAND20_INTEGRATION_PLAN.md) and [2026-12-29 implementation log](docs/integrations/GAIAHAND20_IMPLEMENTATION_2026-12-29.md) (physical-hand acceptance remains pending).
The [FAIRINO FR3 integration](docs/integrations/fr3.md) provides an independent
SDK-backed ROS 2 driver, bounded SDK process, standalone fairino3_v6 URDF assets,
CR5-style strict/differential IK, Web presets, and an independent MuJoCo simulation entry sharing the common runtime. ROS Humble builds, fake DDS and browser workflows are validated; physical FR3 acceptance remains pending.
[CR5](docs/integrations/cr5.md) and
[Aero Hand Open](docs/integrations/loophand.md) are independent ROS 2 driver
packages and composable plugins. Their [combined example](examples/cr5_loophand/README.md)
contains assembly/deployment configuration only. Real-hardware gates and the
hand's current read-only boundary are documented explicitly.
The [Vader 5 Pro input component](src/common/morla_vader5_input/README.md)
reuses the supplied SDK and common controllers for gamepad teleoperation,
recording and the same training/policy contracts as other inputs.
The [host build and hardware acceptance guide](docs/testing/host_build_and_hardware_acceptance.md)
lists remaining post-refactor checks, target-host commands and per-device evidence requirements.
The [Jodell EPG50-060 gripper driver](src/robots/jodell/morla_epg_driver/README.md)
wraps the supplied Python SDK as an independent ROS 2 / MORLA component;
real motion requires commissioning of activation, feedback and stop/watchdog behavior.
The [CR5 right-controller / hand-tracking VR guide](docs/integrations/cr5_vr.md)
uses the migrated arm-only URDF and local Pinocchio IK, with disarmed startup,
fake rehearsal and real deployment steps; physical
teleoperation acceptance remains pending.
The composable architecture implementation was committed on 2026-10-28; see the
[implementation record](docs/architecture_refactor/CHANGE_LOG_2026-10-28.md) and
[remaining acceptance gates](docs/architecture_refactor/progress.md).
The [refactoring plan](docs/COMPOSABLE_ARCHITECTURE_PLAN.md) and
[`docs/TODO.md`](docs/TODO.md) retain design and follow-up context; implementation
does not imply real-device or deployed-model acceptance.
The [coordinate and kinematics optimization plan](docs/coordinate_kinematics_optimization_plan.md)
records the implemented coordinate contract, Nero J2 zero correction, named
URDF tool-chain resolver, measured-state TF bridge, and validation evidence.
The active tool remains the legacy solver tip until the real SDK flange,
connector, and task TCP are checked against the physical assembly; see the
plan for that hardware boundary.

For the current Nero bilateral installation, use the [joint mirror convention and HOME posture](docs/nero_joint_conventions.md) when deriving mirrored arm targets: J1/J3/J5/J6 reverse sign; J2/J4/J7 keep the same sign.

The web UI source is in `src/common/morla_web_manager/web`; build it with `npm ci && npm run build` there.

## Migration state

Use one validated `profile_id` across teleop/simulation, data collection, policy, and Web. Typical checks:

```bash
source /opt/ros/humble/setup.bash
source MORLA/install/setup.bash
ros2 run morla_core morla-profile validate-all
```

Run hardware only after completing the device-specific P11 checklist. The current acceptance boundary and test limitations are recorded in `docs/migration_progress.md`.

## Nero hardware Web startup

Use `bash scripts/nero_web_start.sh` on the robot host, or add `--no-quest` to skip ADB. It checks USB-CAN/serial devices, activates the host CAN mapping, grants serial access, loads ROS, stops old MORLA services and port 8080 listeners, prepares Quest port forwarding, then starts Web in the foreground. See [the complete startup guide](docs/nero_web_start.md) for prerequisites and read-only `--dry-run`.
