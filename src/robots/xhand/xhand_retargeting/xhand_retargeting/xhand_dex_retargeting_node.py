#!/usr/bin/env python3
"""Single-side DexPilot node publishing standard named XHand commands."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseStamped
from morla_core.ownership import PolicyLease, fresh_header
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from xhand_retargeting.preprocess import (
    preprocess_xhand_geort_landmarks,
    preprocess_xhand_landmarks,
)


HAND_JOINT_NAMES = (
    "thumb_bend_joint", "thumb_rota_joint1", "thumb_rota_joint2",
    "index_bend_joint", "index_joint1", "index_joint2", "mid_joint1",
    "mid_joint2", "ring_joint1", "ring_joint2", "pinky_joint1", "pinky_joint2",
)


def urdf_values_to_hardware(joint_values, retargeter, side, index_bend_sign=None):
    """Map URDF target names to the vendor order and apply the legacy sign once."""
    side = str(side).strip().lower()
    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")
    values = np.asarray(joint_values, dtype=float)
    names = tuple(str(name) for name in retargeter.joint_names)
    if values.shape != (len(names),) or len(set(names)) != len(names):
        raise ValueError("retargeter joint output and names do not align")
    if not np.isfinite(values).all():
        raise ValueError("retargeter produced non-finite joint values")
    prefix = f"{side}_hand_"
    expected = tuple(prefix + name for name in HAND_JOINT_NAMES)
    missing = sorted(set(expected) - set(names))
    if missing:
        raise ValueError(f"retargeter is missing configured XHand joints: {missing}")
    lut = dict(zip(names, values))
    result = np.asarray([lut[name] for name in expected], dtype=float)
    sign = (-1.0 if side == "right" else 1.0) if index_bend_sign is None else float(index_bend_sign)
    if sign not in (-1.0, 1.0):
        raise ValueError("index_bend_sign must be either -1 or 1")
    if not getattr(retargeter, "outputs_hardware_index_bend", False):
        result[3] *= sign
    return result


def _reset_node_retargeter_state(node) -> None:
    """Clear smoothing and stateful retargeter buffers (works on SimpleNamespace mocks)."""
    node._last_target = None
    if hasattr(node, "_last_step_mono"):
        node._last_step_mono = 0.0
    ret = getattr(node, "retargeter", None)
    if ret is not None and hasattr(ret, "reset"):
        ret.reset()


class XHandDexRetargetingNode(Node):
    def __init__(self):
        super().__init__("xhand_dex_retargeting_node")
        self.declare_parameter("side", "left")
        self.declare_parameter("input_topic", "/hand_landmarks")
        self.declare_parameter("retarget_backend", "dexpilot")
        self.declare_parameter("retarget_config_file", "")
        self.declare_parameter("geort_model_dir", "")
        self.declare_parameter("geort_checkpoint_file", "")
        self.declare_parameter("geort_device", "cpu")
        self.declare_parameter("causal_geort_model_dir", "")
        self.declare_parameter("causal_geort_checkpoint_file", "")
        self.declare_parameter("causal_geort_use_safety", True)
        self.declare_parameter("causal_geort_thumb_remap", True)
        self.declare_parameter("causal_geort_use_sightline", True)
        self.declare_parameter("head_pose_topic", "/quest3/head_pose")
        self.declare_parameter("wrist_pose_topic", "")
        self.declare_parameter("description_model_id", "")
        self.declare_parameter("preprocess_mode", "legacy_xhand_pinky")
        # Unity -> XHand frame. The legacy XNero path is an X flip.
        self.declare_parameter(
            "input_basis", [-1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter("index_bend_sign", 1.0)
        self.declare_parameter("joint_lower_limits", [0.0])
        self.declare_parameter("joint_upper_limits", [0.0])
        self.declare_parameter("smoothing_alpha", 0.7)
        self.declare_parameter("enable_thumb_fix", True)
        self.declare_parameter("require_armed", True)
        self.declare_parameter("command_topic", "")
        self.declare_parameter("target_topic", "")

        self.side = str(self.get_parameter("side").value).strip().lower()
        if self.side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self.input_topic = str(self.get_parameter("input_topic").value).strip()
        self.preprocess_mode = str(self.get_parameter("preprocess_mode").value).strip()
        self.index_bend_sign = float(self.get_parameter("index_bend_sign").value)
        self.joint_lower_limits = np.asarray(
            self.get_parameter("joint_lower_limits").value, dtype=float
        )
        self.joint_upper_limits = np.asarray(
            self.get_parameter("joint_upper_limits").value, dtype=float
        )
        self.smoothing_alpha = float(self.get_parameter("smoothing_alpha").value)
        self.enable_thumb_fix = bool(self.get_parameter("enable_thumb_fix").value)
        self.require_armed = bool(self.get_parameter("require_armed").value)
        if not 0.0 <= self.smoothing_alpha <= 1.0:
            raise ValueError("smoothing_alpha must be in [0, 1]")
        if (self.joint_lower_limits.shape != (12,) or self.joint_upper_limits.shape != (12,)
                or not np.isfinite(self.joint_lower_limits).all()
                or not np.isfinite(self.joint_upper_limits).all()
                or np.any(self.joint_lower_limits >= self.joint_upper_limits)):
            raise ValueError("joint limits must be finite profile-derived 12-vectors")
        if self.preprocess_mode not in ("legacy_xhand", "legacy_xhand_pinky"):
            raise ValueError("unsupported XHand preprocessing mode")

        self.retarget_backend = str(self.get_parameter("retarget_backend").value).strip().lower()
        if self.retarget_backend not in ("dexpilot", "geort", "causal_geort"):
            raise ValueError("retarget_backend must be 'dexpilot', 'geort', or 'causal_geort'")

        model_id = str(self.get_parameter("description_model_id").value).strip() or f"xhand_{self.side}"
        if self.retarget_backend == "geort":
            from xhand_retargeting.geort_backend import XHandGeoRTBackend

            geort_model_dir = str(self.get_parameter("geort_model_dir").value).strip() or None
            geort_ckpt = str(self.get_parameter("geort_checkpoint_file").value).strip() or None
            geort_device = str(self.get_parameter("geort_device").value).strip() or "cpu"
            self.retargeter = XHandGeoRTBackend(
                side=self.side,
                model_dir=geort_model_dir,
                checkpoint_path=geort_ckpt,
                device=geort_device,
            )
        elif self.retarget_backend == "causal_geort":
            from xhand_retargeting.causal_geort_backend import XHandCausalGeoRTBackend

            cg_model_dir = str(self.get_parameter("causal_geort_model_dir").value).strip() or None
            cg_ckpt = str(self.get_parameter("causal_geort_checkpoint_file").value).strip() or None
            geort_device = str(self.get_parameter("geort_device").value).strip() or "cpu"
            self.retargeter = XHandCausalGeoRTBackend(
                side=self.side,
                model_dir=cg_model_dir,
                checkpoint_path=cg_ckpt,
                device=geort_device,
                use_safety=bool(self.get_parameter("causal_geort_use_safety").value),
                thumb_remap=bool(self.get_parameter("causal_geort_thumb_remap").value),
                use_sightline=bool(self.get_parameter("causal_geort_use_sightline").value),
                enable_ros_pose_listener=False,
            )
        else:
            from dex_retargeting.retargeting_config import RetargetingConfig

            config_path = self._config_path()
            config = yaml.safe_load(config_path.read_text(encoding="utf-8"))["retargeting"]
            from morla_core.resource_locator import resolve_robot_asset

            config["urdf_path"] = str(resolve_robot_asset(model_id))
            self.retargeter = RetargetingConfig.from_dict(config).build()

        command_topic = str(self.get_parameter("command_topic").value).strip()
        target_topic = str(self.get_parameter("target_topic").value).strip()
        self.command_topic = command_topic or f"/{self.side}_hand/joint_commands"
        self.target_topic = target_topic or f"/{self.side}_hand/retarget_targets"
        self._command_pub = self.create_publisher(JointState, self.command_topic, 1)
        self._target_pub = self.create_publisher(JointState, self.target_topic, 1)
        self._status_pub = self.create_publisher(
            String, f"/teleop/writer_status/{self.side}_ee", 10
        )
        self._last_target = None
        self._last_step_mono = 0.0
        self._head_pose = None
        self._head_pose_at = 0.0
        self._wrist_pose = None
        self._wrist_pose_at = 0.0
        self._armed = False
        self._last_landmarks_at = 0.0
        self._input_valid_after = 0.0
        self.input_timeout_s = 0.5
        self._policy_lease = PolicyLease()
        self._lease_sub, self._ack_pub = self._policy_lease.bind(
            self, writer=f"{self.side}_ee", callback=self._on_ownership
        )
        self.create_subscription(
            PoseArray, f"{self.input_topic}/{self.side}", self._on_landmarks,
            qos_profile_sensor_data,
        )
        self.create_subscription(Bool, "/teleop/armed", self._on_armed, 10)
        self.create_subscription(Bool, "/teleop/disarm", self._on_disarm, 10)
        self.create_subscription(
            String, "/quest3/input_epoch", self._on_epoch,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        if self.retarget_backend == "causal_geort" and bool(self.get_parameter("causal_geort_use_sightline").value):
            pose_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            head_topic = str(self.get_parameter("head_pose_topic").value).strip() or "/quest3/head_pose"
            wrist_topic = (
                str(self.get_parameter("wrist_pose_topic").value).strip()
                or f"/quest3/{self.side}_wrist_pose"
            )
            self.create_subscription(PoseStamped, head_topic, self._on_head_pose, pose_qos)
            self.create_subscription(PoseStamped, wrist_topic, self._on_wrist_pose, pose_qos)
        self._status_timer = self.create_timer(0.2, self._publish_runtime_status)
        self.get_logger().info(
            f"XHand retargeting backend={self.retarget_backend} side={self.side}; "
            f"input={self.input_topic}/{self.side}; standard command={self.command_topic}; "
            f"description={model_id}"
        )

    def _config_path(self) -> Path:
        supplied = str(self.get_parameter("retarget_config_file").value).strip()
        if supplied:
            path = Path(supplied)
        else:
            path = Path(get_package_share_directory("xhand_retargeting")) / "config" / (
                f"xhand_{self.side}_dexpilot.yml"
            )
        if not path.is_file():
            raise FileNotFoundError(f"XHand retarget config does not exist: {path}")
        return path

    def _on_ownership(self, msg):
        previous = self._policy_lease.activity
        accepted = self._policy_lease.update(msg.data)
        if not self._policy_lease.manual_allowed:
            self._armed = False
            _reset_node_retargeter_state(self)
        elif accepted and self._policy_lease.activity == "human" and previous in ("policy", "playback"):
            # Human takeover starts with new landmarks after the upstream start gate.
            self._armed = self._input_fresh()
            _reset_node_retargeter_state(self)
        elif accepted and self._policy_lease.activity is None and previous is not None:
            # A policy stop/release returns control to the explicit start gate.
            self._armed = False
            _reset_node_retargeter_state(self)
        # Repeated HUMAN/IDLE heartbeats neither re-arm a frozen writer nor
        # disarm a manually started writer or reset its smoothing state.

    def _reset_retargeter_state(self):
        _reset_node_retargeter_state(self)

    def _on_head_pose(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        arr = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
        if np.isfinite(arr).all():
            self._head_pose = arr
            self._head_pose_at = time.monotonic()

    def _on_wrist_pose(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        arr = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
        if np.isfinite(arr).all():
            self._wrist_pose = arr
            self._wrist_pose_at = time.monotonic()

    def _on_armed(self, msg: Bool):
        if bool(msg.data) and self._policy_lease.manual_allowed and self._input_fresh():
            self._armed = True
            _reset_node_retargeter_state(self)
        else:
            self._armed = False

    def _on_disarm(self, msg: Bool):
        if msg.data:
            self._armed = False
            _reset_node_retargeter_state(self)

    def _on_epoch(self, _msg: String):
        self._armed = False
        _reset_node_retargeter_state(self)
        self._last_landmarks_at = 0.0
        self._input_valid_after = self.get_clock().now().nanoseconds * 1e-9

    def _input_fresh(self):
        return bool(self._last_landmarks_at) and time.monotonic() - self._last_landmarks_at <= self.input_timeout_s

    def _publish_runtime_status(self):
        if not self._input_fresh() or not self._policy_lease.manual_allowed:
            if self._armed or self._last_target is not None:
                _reset_node_retargeter_state(self)
            self._armed = False
            self._last_target = None
        payload = {
            "writer_id": f"{self.side}_ee",
            "armed": bool(self._armed),
            "input_fresh": self._input_fresh(),
            "ownership": self._policy_lease.activity,
            "sent_at": time.time(),
        }
        self._status_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _on_landmarks(self, msg: PoseArray):
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        if not fresh_header(msg, now_ros, timeout=self.input_timeout_s):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp and stamp <= self._input_valid_after:
            return
        if len(msg.poses) != 21:
            self.get_logger().warning(f"rejecting landmarks: expected 21, got {len(msg.poses)}")
            return
        points = np.asarray(
            [[pose.position.x, pose.position.y, pose.position.z] for pose in msg.poses],
            dtype=float,
        )
        if not np.isfinite(points).all():
            self.get_logger().warning("rejecting non-finite Quest landmarks")
            return
        if not self._input_fresh():
            self._armed = False
            _reset_node_retargeter_state(self)
        self._last_landmarks_at = time.monotonic() - (max(0.0, now_ros - stamp) if stamp else 0.0)
        activity = self._policy_lease.activity
        if not self._policy_lease.manual_allowed or activity in ("policy", "playback", "unknown"):
            return
        if self.require_armed and not self._armed:
            return
        try:
            input_basis = np.asarray(
                self.get_parameter("input_basis").value, dtype=float
            )
            retargeter = self.retargeter
            if self.retarget_backend == "geort":
                robot_points = preprocess_xhand_geort_landmarks(
                    points, self.side, input_basis=input_basis
                )
                values = retargeter.retarget(robot_points)
            elif self.retarget_backend == "causal_geort":
                robot_points = preprocess_xhand_geort_landmarks(
                    points, self.side, input_basis=input_basis
                )
                now_m = time.monotonic()
                dt_s = (now_m - self._last_step_mono) if self._last_step_mono > 0.0 else None
                self._last_step_mono = now_m
                hp = self._head_pose if (self._head_pose is not None and now_m - self._head_pose_at <= self.input_timeout_s) else None
                wp = self._wrist_pose if (self._wrist_pose is not None and now_m - self._wrist_pose_at <= self.input_timeout_s) else None
                values = retargeter.retarget(
                    robot_points, raw_unity=points, wrist_pose=wp, head_pose=hp, dt=dt_s
                )
            else:
                robot_points = preprocess_xhand_landmarks(
                    points, self.side, self.preprocess_mode,
                    input_basis=input_basis,
                )
                retargeting_type = retargeter.optimizer.retargeting_type
                indices = retargeter.optimizer.target_link_human_indices
                if retargeting_type == "POSITION":
                    references = robot_points[indices, :]
                else:
                    origins, targets = indices[0, :], indices[1, :]
                    references = robot_points[targets, :] - robot_points[origins, :]
                values = retargeter.retarget(references)
            values = urdf_values_to_hardware(
                values, retargeter, self.side, self.index_bend_sign
            )
            values = self._postprocess_thumb(robot_points, values)
            values = np.clip(values, self.joint_lower_limits, self.joint_upper_limits)
            if self._last_target is not None:
                values = (
                    self.smoothing_alpha * values
                    + (1.0 - self.smoothing_alpha) * self._last_target
                )
            self._last_target = values.copy()
        except (ValueError, KeyError, IndexError, RuntimeError) as exc:
            self.get_logger().error(f"retargeting rejected frame: {exc}")
            return

        now = self.get_clock().now().to_msg()
        target = JointState()
        target.header.stamp = now
        target.header.frame_id = f"{self.side}_hand"
        target.name = list(HAND_JOINT_NAMES)
        target.position = [float(value) for value in values]
        self._target_pub.publish(target)
        command = JointState()
        command.header = target.header
        command.name = target.name
        command.position = target.position
        self._command_pub.publish(command)

    def _postprocess_thumb(self, landmarks, values):
        if not self.enable_thumb_fix:
            return values
        mcp, ip, tip = landmarks[2], landmarks[3], landmarks[4]
        total = float(np.linalg.norm(tip - mcp))
        segments = float(np.linalg.norm(ip - mcp) + np.linalg.norm(tip - ip))
        straightness = total / max(segments, 0.001)
        if straightness > 0.85:
            factor = (straightness - 0.85) / 0.15 * 0.3
            values[2] *= 1.0 - factor
        return values


def main(args=None):
    rclpy.init(args=args)
    node = XHandDexRetargetingNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
