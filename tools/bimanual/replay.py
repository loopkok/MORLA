"""Offline MuJoCo kinematic replay of evaluated hands, including Gaia DIP followers.

The recorded root transforms are already right-handed world-from-hand transforms.
No ROS, hardware, closed-loop dynamics, or inferred robot arm trajectories.
"""

from __future__ import annotations

from queue import SimpleQueue
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np


_SIDES = ("left", "right")
_PLUGINS = {"X": "morla.xhand.hand", "G": "morla.stellarobot.gaiahand20"}


def add_replay_arguments(parser):
    parser.add_argument(
        "--check-only", action="store_true", help="无窗口逐帧验证 MuJoCo 运动学和评估结果中的指尖位置"
    )
    parser.add_argument("--speed", type=float, default=1.0, help="回放倍速，默认 1")
    parser.add_argument("--once", action="store_true", help="只播放一遍，默认循环")


def _position_xhand(body, side):
    """Undo the xnero link-7-to-palm offset baked into the extracted MJCF."""
    from scipy.spatial.transform import Rotation

    mesh = body.find(f"geom[@mesh='{side}__{side}_hand_link']")
    if mesh is None:
        raise ValueError(f"XHand {side} 模型缺少手根参考网格")
    rot = Rotation.from_quat(np.roll(np.fromstring(mesh.get("quat"), sep=" "), -1)).inv()
    xyz = -rot.apply(np.fromstring(mesh.get("pos"), sep=" "))
    body.set("pos", " ".join(map(str, xyz)))
    body.set("quat", " ".join(map(str, np.roll(rot.as_quat(), 1))))


def _hand_scene(pair):
    """Use the production assembly compiler, joint mappings and meshes."""
    from morla_core.composition import compile_system
    from morla_runtime.composable_scene import build_scene

    instances = {
        side: dict(plugin=_PLUGINS[family], backend="sim", parameters={"side": side})
        for side, family in zip(_SIDES, pair)
    }
    capture = dict(
        state=[s + ".position" for s in _SIDES],
        action=[s + ".position_target" for s in _SIDES],
        images={},
    )
    scene = build_scene(
        compile_system(
            dict(
                assembly_version=1,
                assembly_id="hand_replay",
                revision=1,
                instances=instances,
                capture=capture,
            )
        )
    )
    root = ET.fromstring(scene["xml"])
    world = root.find("worldbody")
    # Kinematic analysis only. Do not render the original workcell floor or
    # hundreds of touch taxels. Keep the actual meshes and joint equalities.
    world.remove(world.find("geom[@name='scene_floor']"))
    for section in ("sensor", "actuator", "contact"):
        root.remove(root.find(section))
    for parent in world.iter("body"):
        for tag in parent.findall("site") + parent.findall("geom"):
            if not tag.get("mesh") or "connector" in tag.get("mesh"):
                parent.remove(tag)
    assets = root.find("asset")
    used = {g.get("mesh") for g in world.iter("geom")}
    for mesh in assets.findall("mesh"):
        if mesh.get("name") not in used:
            assets.remove(mesh)
    ET.SubElement(
        assets,
        "texture",
        type="skybox",
        builtin="gradient",
        width="128",
        height="128",
        rgb1=".08 .11 .15",
        rgb2=".18 .22 .29",
    )
    for side, family in zip(_SIDES, pair):
        mount = world.find(f"body[@name='{side}__mount']")
        mount.set("mocap", "true")
        if family == "X":
            _position_xhand(mount.find("body"), side)
        for j, finger in enumerate(("thumb", "index", "middle", "ring", "little")):
            if family == "X":
                suffix = ("thumb_rota", "index_rota", "mid", "ring", "pinky")[j]
                name = f"{side}__{side}_hand_{suffix}_tip"
                tip = mount.find(f".//geom[@mesh='{name}']")
                parent = mount.find(f".//geom[@mesh='{name}']/..")
                pos = tip.get("pos")
            else:
                parent = mount.find(f".//body[@name='{side}__{side}_{finger}_tip_link']")
                pos = "0 0 0"
            ET.SubElement(
                parent, "site", name=f"robot_{side}_{j}", pos=pos, size=".0045", rgba="0.15 0.96 0.76 1"
            )
            reference = ET.SubElement(world, "body", name=f"human_{side}_{j}", mocap="true")
            ET.SubElement(reference, "site", size=".004", rgba="1 0.55 0.14 1")
    return ET.tostring(root, encoding="unicode"), scene["joint_map"]


def _field(arrays, key, shape):
    if key not in arrays:
        raise ValueError(f"结果缺少 {key}，请使用包含该组合的评估结果")
    data = np.asarray(arrays[key], dtype=float)
    if data.shape != shape or not np.isfinite(data).all():
        raise ValueError(f"{key} 应为有限值，预期尺寸 {shape}，实际 {data.shape}")
    return data


class HandReplay:
    def __init__(self, arrays, pair):
        import mujoco as mj
        from scipy.spatial.transform import Rotation

        self.mj = mj
        if pair not in ("XX", "GG", "XG", "GX"):
            raise ValueError(f"未知组合 {pair}")
        self.pair = pair
        self.times = np.asarray(arrays["time_s"], dtype=float)
        if (
            self.times.ndim != 1
            or not self.times.size
            or not np.isfinite(self.times).all()
            or np.any(np.diff(self.times) <= 0)
        ):
            raise ValueError("time_s 应为严格递增的时间序列")
        n = len(self.times)
        self.human = _field(arrays, "human_tips", (n, 2, 5, 3))
        self.tips = np.empty_like(self.human)
        xml, joint_map = _hand_scene(pair)
        self.model = model = mj.MjModel.from_xml_string(xml)
        self.data = mj.MjData(model)
        self.root_xyz = np.empty((n, 2, 3))
        self.root_quat = np.empty((n, 2, 4))
        self.qpos = np.zeros((n, model.nq))
        for i, (side, family) in enumerate(zip(_SIDES, pair)):
            prefix = family + "_" + side + "_"
            names = arrays[prefix + "names"].tolist()
            if len(names) != len(joint_map[side]) or set(names) != set(joint_map[side]):
                raise ValueError(f"{prefix}names 与模型关节不匹配")
            indices = [model.joint(joint_map[side][name]).qposadr[0] for name in names]
            self.qpos[:, indices] = _field(arrays, prefix + "q", (n, len(names)))
            self.tips[:, i] = _field(arrays, prefix + "tips", (n, 5, 3))
            transform = _field(arrays, prefix + "root", (n, 4, 4))
            rot = transform[:, :3, :3]
            if (
                not np.allclose(transform[:, 3], [0, 0, 0, 1])
                or not np.allclose(rot @ rot.transpose(0, 2, 1), np.eye(3), atol=1e-5)
                or not np.allclose(np.linalg.det(rot), 1, atol=1e-5)
            ):
                raise ValueError(f"{prefix}root 不是右手刚体变换")
            self.root_xyz[:, i] = transform[:, :3, 3]
            self.root_quat[:, i] = np.roll(Rotation.from_matrix(rot).as_quat(), 1, axis=1)
        # As in MujocoDeviceSession._update_followers: mj_forward does not
        # enforce equality constraints when applying recorded qpos directly.
        for i in range(model.neq):
            if (
                self.data.eq_active[i]
                and model.eq_type[i] == mj.mjtEq.mjEQ_JOINT
                and model.eq_obj2id[i] >= 0
            ):
                dst, src = model.jnt_qposadr[[model.eq_obj1id[i], model.eq_obj2id[i]]]
                delta = self.qpos[:, src] - model.qpos0[src]
                self.qpos[:, dst] = model.qpos0[dst] + np.polynomial.polynomial.polyval(
                    delta, model.eq_data[i, :5]
                )
        self.mount_ids = [model.body(s + "__mount").mocapid[0] for s in _SIDES]
        self.human_ids = [model.body(f"human_{s}_{j}").mocapid[0] for s in _SIDES for j in range(5)]
        self.site_ids = [model.site(f"robot_{s}_{j}").id for s in _SIDES for j in range(5)]

    def set_frame(self, i):
        data = self.data
        data.time = self.times[i]
        data.qpos[:] = self.qpos[i]
        data.mocap_pos[self.mount_ids] = self.root_xyz[i]
        data.mocap_quat[self.mount_ids] = self.root_quat[i]
        data.mocap_pos[self.human_ids] = self.human[i].reshape(-1, 3)
        self.mj.mj_forward(self.model, data)
        observed = data.site_xpos[self.site_ids].reshape(2, 5, 3)
        return float(np.linalg.norm(observed - self.tips[i], axis=-1).max())

    def verify(self):
        errors = np.array([self.set_frame(i) for i in range(len(self.times))])
        worst = errors.max() * 1000
        print(f"MuJoCo {self.pair} · {len(errors)} 帧 · " f"MJCF 与保存的指尖 FK 最大差 {worst:.3f} mm")
        # The two legacy XHand assets have slightly different distal lengths.
        if not np.isfinite(worst) or worst > 1:
            raise ValueError("指尖模型差异超过 1 mm，请核对模型、手根坐标和关节映射")

    def play(self, speed, once):
        import os

        if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
            raise RuntimeError("未找到图形显示器，请在桌面运行或改用 --check-only")
        import mujoco.viewer as viewer

        # The passive viewer's key callback executes on a separate UI thread.
        keys = SimpleQueue()
        self.set_frame(0)
        lo = np.minimum(self.root_xyz.min(axis=(0, 1)), self.human.min(axis=(0, 1, 2)))
        hi = np.maximum(self.root_xyz.max(axis=(0, 1)), self.human.max(axis=(0, 1, 2)))
        lo = np.minimum(lo, self.tips.min(axis=(0, 1, 2)))
        hi = np.maximum(hi, self.tips.max(axis=(0, 1, 2)))
        print("橙色为人手指尖，绿色为机器人模型指尖。空格暂停/继续，J、K 逐帧，R 重播。")
        with viewer.launch_passive(
            self.model, self.data, key_callback=keys.put, show_left_ui=False, show_right_ui=False
        ) as view:
            with view.lock():
                view.cam.lookat[:] = (hi + lo) / 2
                view.cam.distance = max(0.45, np.linalg.norm(hi - lo) * 1.4)
                view.cam.azimuth = 90
                view.cam.elevation = -32
            paused = False
            frame = 0
            cursor = 0.0
            last = time.monotonic()
            while view.is_running():
                now = time.monotonic()
                if not paused:
                    cursor += (now - last) * speed
                last = now
                while not keys.empty():
                    code = keys.get()
                    if code == 32:
                        paused = not paused
                    elif code == ord("R"):
                        cursor = 0.0
                    elif code in (ord("J"), ord("K")):
                        paused = True
                        frame = min(
                            len(self.times) - 1, max(0, frame + (1 if code == ord("K") else -1))
                        )
                        cursor = self.times[frame]
                frame = max(0, np.searchsorted(self.times, cursor, side="right") - 1)
                with view.lock():
                    self.set_frame(frame)
                if hasattr(view, "set_texts"):
                    view.set_texts(
                        (
                            None,
                            None,
                            f"MORLA  {self.pair}   {self.times[frame]:.2f} s   {speed:g}x\n"
                            "Orange: human    Green: model\nSpace: pause    J/K: step    R: restart",
                            "",
                        )
                    )
                view.sync()
                if not paused and cursor > self.times[-1] + 0.1 * speed:
                    if once:
                        break
                    cursor = 0.0
                time.sleep(0.008)


def replay(args):
    """Read an evaluation archive; replay its transforms without interpolation."""
    if not np.isfinite(args.speed) or args.speed <= 0:
        raise ValueError("--speed 必须为正的有限数")
    with np.load(args.input, allow_pickle=False) as arrays:
        scene = HandReplay(arrays, args.pair)
    scene.verify()
    if not args.check_only:
        scene.play(args.speed, args.once)
    return 0
