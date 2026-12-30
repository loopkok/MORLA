"""Read-only recorder for MORLA-XR hand streams. No robot nodes or commands.

The app sends wrist and wrist-local landmarks in one UDP datagram or two
consecutive lines of the same TCP connection. The two lines have independent
envelope sequences. ROS v3 republishes a snapshot on *each* field update.
"""

from __future__ import annotations

from collections import Counter
import json
import math
import os
import selectors
import socket
import sys
import time

import numpy as np

from morla_input.packet_guard import PacketGuard
from morla_input.quest_snapshot import validate_snapshot, validate_values


# In a single HandLandmarkStreamer update both lines are wrapped back-to-back.
# Do not apply the inter-hand pairing tolerance to stale fields within a side.
_FIELD_SKEW_NS = 5_000_000
_SIDES = ("left", "right")
_WORLD = "quest3_tracking_world_unity"


def add_record_arguments(parser, *, pilot=False):
    parser.add_argument(
        "--source",
        choices=["udp", "tcp", "ros2"],
        default="udp",
        help="MORLA-XR UDP/TCP 直连或 MORLA ROS 2 v3 只读旁听",
    )
    parser.add_argument("--host", help="本机监听地址，UDP 默认 0.0.0.0，TCP 默认 127.0.0.1")
    parser.add_argument("--port", type=int, help="UDP 默认 9000，TCP 默认 8000")
    parser.add_argument(
        "--duration",
        type=float,
        default=15.0 if pilot else 20.0,
        help="每个动作的录制秒数，默认 15" if pilot else "双手就绪后的录制秒数，默认 20",
    )
    parser.add_argument("--wait-timeout", type=float, default=30.0, help="等待双手的超时秒数")


class _Stop(Exception):
    """Stop without discarding any samples already collected."""


class _Recorder:
    def __init__(self, args, emit, on_progress=None):
        self.args = args
        self.emit = emit
        self.on_progress = on_progress
        self.counts = Counter()
        self.epoch = None
        self.last_sequence = {}
        self.last_time = {}
        self.last_valid = {}
        self.ready = {}
        self.start = None
        self.wait_start = time.monotonic()
        self.progress = self.wait_start + 2

    def step(self):
        now = time.monotonic()
        if self.start is None and now - self.wait_start >= self.args.wait_timeout:
            raise _Stop("wait_timeout")
        if self.start is not None and now - self.start >= self.args.duration:
            raise _Stop("duration")
        if self.start is not None and self.on_progress:
            self.on_progress(now - self.start)
        if now >= self.progress:
            self.progress = now + 2
            if self.start is None:
                status = f"等待双手同时可见，已收到 {' / '.join(self.ready) or '无'}"
            else:
                status = f"录制 {now-self.start:.1f}/{self.args.duration:g} s"
                missing = [side for side in _SIDES if now - self.last_valid[side] > 0.5]
                if missing:
                    status += " · 跟踪中断 " + "/".join(missing)
            print(
                f"{status} · 左 {self.counts['left']} · 右 {self.counts['right']}",
                file=sys.stderr,
                flush=True,
            )

    def sample(self, side, wrist, points, sent_ns, recv_ns, sequence, epoch):
        if self.epoch is not None and self.epoch != epoch:
            raise _Stop("source_session_changed")
        self.epoch = epoch
        if not 0 < sent_ns < 2**63 or not 0 <= sequence < 2**63:
            self.counts["invalid_timestamp_or_sequence"] += 1
            return
        if sequence <= self.last_sequence.get(side, -1) or sent_ns <= self.last_time.get(side, -1):
            self.counts["out_of_order"] += 1
            return
        self.last_sequence[side] = sequence
        self.last_time[side] = sent_ns
        wrist = np.asarray(wrist, dtype=float)
        points = np.asarray(points, dtype=float)
        # The XR app fills missing joints with zeros. Joint zero is the wrist.
        valid = not np.any(np.all(points[1:] == 0, axis=1))
        if valid:
            self.last_valid[side] = time.monotonic()
        else:
            self.counts["missing_joint"] += 1
        sample = (side, wrist, points, sent_ns, recv_ns, sequence, epoch, valid)
        if self.start is None:
            if not valid:
                self.ready.pop(side, None)
                return
            self.ready[side] = sample
            if len(self.ready) != 2:
                return
            left, right = (self.ready[k] for k in _SIDES)
            if abs(left[3] - right[3]) > 50_000_000:
                return
            self.start = time.monotonic()
            print("双手就绪，开始录制。Ctrl+C 提前结束。", file=sys.stderr, flush=True)
            for item in sorted(self.ready.values(), key=lambda row: row[4]):
                self.emit(*item)
                self.counts[item[0]] += 1
            self.ready.clear()
        else:
            self.emit(*sample)
            self.counts[side] += 1

    def snapshot(self, payload, side, recv_ns):
        """Subscribe to unfiltered hand snapshot events, never the EMA PoseArray."""
        try:
            row = json.loads(payload)
            validate_snapshot(row)
        except (ValueError, TypeError, OverflowError, RecursionError):
            self.counts["invalid_snapshot"] += 1
            return
        if row["side"] != side or row["source"] != "hand":
            self.counts["ignored_source"] += 1
            return
        if row["basis"] != "unity_left_handed_v1" or row["frame_id"] != _WORLD:
            raise _Stop("unsupported_frame")
        pose = row["fields"]["pose"]
        lm = row["fields"].get("landmarks")
        # Pose-triggered snapshots contain the previous landmarks.
        if lm is None or lm["sequence"] != row["sequence"]:
            return
        if (
            lm["sequence"] != pose["sequence"] + 1
            or not 0 <= lm["sent_ns"] - pose["sent_ns"] <= _FIELD_SKEW_NS
        ):
            self.counts["unmatched_wrist"] += 1
            return
        self.sample(
            side, pose["values"], lm["values"], lm["sent_ns"], recv_ns, lm["sequence"], row["epoch"]
        )


class _Wire:
    """Decode MORLA-XR @q3m with the same clock/session guard as MORLA's ROS bridge."""

    def __init__(self, recorder):
        self.rec = recorder
        # Keep all five clock samples within PacketGuard's 10 s lifetime even
        # with delayed responses. Its lowest-RTT sample may be the oldest.
        self.guard = PacketGuard(sync_interval_s=1.0)
        self.wrists = {}

    def line(self, line, peer, recv_ns, send):
        if line.startswith("@q3sync_ack "):
            if self.guard.handle_sync_ack(line, peer, received_ns=recv_ns):
                self.rec.counts["sync_ack"] += 1
            return
        if not line.startswith("@q3m "):
            self.rec.counts["unsupported_packet"] += 1
            return
        challenge = self.guard.make_sync_challenge(peer, now_ns=recv_ns)
        if challenge:
            send(challenge.encode("ascii"))
        accepted = self.guard.accept(line, received_monotonic=recv_ns / 1e9)
        if accepted is None:
            self.rec.counts["guard_rejected"] += 1
            return
        if self.guard.last_session_change:
            raise _Stop("source_session_changed")
        payload, _ = accepted
        if payload.lower().startswith("body"):
            # Wrist packets alone do not indicate that they are hips-relative.
            raise _Stop("unsupported_frame")
        label, _, text = payload.partition(":")
        parts = label.split("|", 1)[0].strip().lower().split()
        if len(parts) != 2 or parts[0] not in _SIDES or parts[1] not in ("wrist", "landmarks"):
            return
        side, kind = parts
        old = self.wrists.pop(peer, None)
        _, epoch, sequence, source_us = line.split("|", 1)[0].split()
        stamp = int(source_us) * 1000
        try:
            items = [float(v.strip()) for v in text.lstrip(" ,").split(",")]
            if kind == "wrist":
                validate_values("pose", items)
                self.wrists[peer] = (side, epoch, stamp, items)
                return
            points = np.asarray(items).reshape(21, 3).tolist()
            validate_values("landmarks", points)
        except (ValueError, OverflowError):
            self.rec.counts["invalid_payload"] += 1
            return
        if not old or old[:2] != (side, epoch) or not 0 <= stamp - old[2] <= _FIELD_SKEW_NS:
            self.rec.counts["unmatched_wrist"] += 1
            return
        # Match the ROS bridge's wrist centering (before any EMA filtering).
        points = np.asarray(points)
        missing = np.all(points == 0, axis=1)
        points = points - points[0]
        points[missing] = 0
        self.rec.sample(side, old[3], points, stamp, recv_ns, int(sequence), epoch)


def _listen(rec):
    tcp = rec.args.source == "tcp"
    host = rec.args.host or ("127.0.0.1" if tcp else "0.0.0.0")
    port = rec.args.port if rec.args.port is not None else (8000 if tcp else 9000)
    if not 1 <= port <= 65535:
        raise ValueError("端口应在 1–65535 范围内")
    decoder = _Wire(rec)
    clients = {}
    with selectors.DefaultSelector() as selector, socket.socket(
        socket.AF_INET, socket.SOCK_STREAM if tcp else socket.SOCK_DGRAM
    ) as server:
        if tcp:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            server.bind((host, port))
        except OSError as exc:
            raise RuntimeError(
                f"无法监听 {host}:{port}，如果 MORLA 已在接收请用 --source ros2。{exc}"
            ) from exc
        if tcp:
            server.listen()
        server.setblocking(False)
        selector.register(server, selectors.EVENT_READ)
        print(
            f"监听 {rec.args.source} {host}:{port}。请在 MORLA-XR 开启双手裸手位置推流，关闭 IOBT。",
            file=sys.stderr,
            flush=True,
        )
        try:
            while True:
                rec.step()
                for key, _ in selector.select(timeout=0.05):
                    sock = key.fileobj
                    if not tcp:
                        data, peer = server.recvfrom(65536)
                        received = time.monotonic_ns()
                        try:
                            for line in data.decode().splitlines():
                                decoder.line(line, peer, received, lambda msg: server.sendto(msg, peer))
                        except (UnicodeError, OSError):
                            rec.counts["bad_datagram"] += 1
                        finally:
                            decoder.wrists.pop(peer, None)  # Never pair different datagrams.
                    elif sock is server:
                        connection, _ = server.accept()
                        if len(clients) >= 16:
                            connection.close()
                            continue
                        connection.setblocking(False)
                        clients[connection] = b""
                        selector.register(connection, selectors.EVENT_READ)
                    else:
                        try:
                            chunk = sock.recv(65536)
                            if not chunk:
                                raise EOFError
                            lines = (clients[sock] + chunk).split(b"\n")
                            clients[sock] = lines.pop()
                            if len(clients[sock]) > 65536:
                                raise EOFError
                            for line in lines:
                                decoder.line(
                                    line.decode().rstrip("\r"), sock, time.monotonic_ns(), sock.sendall
                                )
                        except (EOFError, UnicodeError, OSError):
                            rec.counts["tcp_closed"] += 1
                            decoder.wrists.pop(sock, None)
                            selector.unregister(sock)
                            del clients[sock]
                            sock.close()
        finally:
            for client in clients:
                client.close()


def _subscribe(rec):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.executors import ExternalShutdownException
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError("ROS 2 模式需要加载 Humble 环境，或使用 --source udp/tcp 直连。") from exc

    rclpy.init(args=[])
    node = None
    try:
        node = Node(f"morla_bimanual_listener_{os.getpid()}")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=32)
        for side in _SIDES:
            node.create_subscription(
                String,
                f"/quest3/{side}_teleop_events",
                lambda m, s=side: rec.snapshot(m.data, s, time.monotonic_ns()),
                qos,
            )
        print("只读监听 /quest3/{left,right}_teleop_events (v3)。", file=sys.stderr, flush=True)
        while rclpy.ok():
            rec.step()
            rclpy.spin_once(node, timeout_sec=0.05)
    except ExternalShutdownException:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def capture(args, emit, *, on_progress=None):
    """Collect both sides. The caller owns saving, pairing and segmentation."""
    if not all(math.isfinite(x) and x > 0 for x in (args.duration, args.wait_timeout)):
        raise ValueError("--duration 与 --wait-timeout 必须是有限正数。")
    rec = _Recorder(args, emit, on_progress)
    try:
        (_subscribe if args.source == "ros2" else _listen)(rec)
        reason = "ros_shutdown"
    except _Stop as exc:
        reason = str(exc)
    except KeyboardInterrupt:
        reason = "interrupted"
    if rec.start is None:
        hints = (
            "检查 ROS_DOMAIN_ID、arm_side:=both、publish_teleop_events:=true 和 convert_to_robot:=false"
            if args.source == "ros2"
            else "检查目标地址、端口和 Quest 的时钟握手"
        )
        raise RuntimeError(
            f"未收到同一会话的双手有效数据 ({reason})。{hints}；使用双手裸手并关闭 IOBT。"
            f" 接收计数 {dict(rec.counts)}"
        )
    if reason != "duration":
        print(f"本次采集提前结束 ({reason})，仅保存已收样本。", file=sys.stderr)
    end = time.monotonic()
    lag = {s: end - rec.last_valid[s] for s in _SIDES}
    if max(lag.values()) > 0.5:
        print("注意：结束时至少一侧已断流超过 0.5 秒，请核对实际录制时长。", file=sys.stderr)
    return {
        "source": args.source,
        "clock": "host_wall_estimate" if args.source == "ros2" else "quest_monotonic",
        "frame": _WORLD,
        "stop_reason": reason,
        "requested_s": args.duration,
        "start_mono_ns": round(rec.start * 1e9),
        "elapsed_s": end - rec.start,
        "trailing_gap_s": lag,
        "counts": dict(rec.counts),
    }
