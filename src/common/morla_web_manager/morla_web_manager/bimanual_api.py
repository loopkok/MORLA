"""Read-only hand experiment jobs shared by both Web Manager entrypoints."""

from collections import deque
from datetime import datetime
from functools import lru_cache
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import uuid
from urllib.parse import quote
from zipfile import BadZipFile

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, Response
from .config import MORLA_WS

PAIRS = ("XX", "GG", "XG", "GX")
FILES = {"summary.csv", "frames.csv", "report.html", "curves.png", "result.npz", "meta.json"}


@lru_cache(maxsize=512)
def _metadata(path, modified):
    if path.suffix == ".json":
        return json.loads(path.read_text())
    import numpy as np

    with np.load(path, allow_pickle=False) as data:
        return json.loads(data["metadata_json"].item())


class HandLab:
    def __init__(self, workspace=MORLA_WS):
        self.root = Path(workspace).resolve()
        self.data = self.root / "data/bimanual"
        self.cli = self.root / "tools/bimanual_cli.py"
        self.python = Path(os.getenv("MORLA_BIMANUAL_PYTHON", self.root / ".venv/bin/python"))
        self.lock = threading.Lock()
        self.viewer = threading.BoundedSemaphore(2)
        self.process = None
        self.job = {}
        self.logs = deque(maxlen=36)

    def catalog(self):
        clips, results, axes = {}, {}, []
        for path in self.data.rglob("*"):
            rel = path.relative_to(self.data)
            if (
                any(p.startswith(".") for p in rel.parts)
                or path.resolve() != path
                or path.suffix not in {".npz", ".json"}
                or path.name == "result.npz"
                or not path.is_file()
            ):
                continue
            try:
                m = _metadata(path, path.stat().st_mtime_ns)
                if m.get("schema") == "morla.bimanual.raw.v1":
                    clips[str(rel)] = dict(
                        label=m["label"],
                        quality=m["quality"],
                        synthetic=m.get("synthetic", False),
                        side=m.get("static_side"),
                        source=m["source"],
                    )
                elif m.get("type") == "fixed_palm_axes_v1":
                    axes.append(str(rel))
                elif path.name == "meta.json" and (path.parent / "result.npz").is_file():
                    results[str(rel.parent)] = dict(
                        rows=m["summary"],
                        synthetic=m["capture"].get("synthetic", False),
                        modified=path.stat().st_mtime_ns,
                    )
            except (OSError, ValueError, KeyError, AttributeError, TypeError, EOFError, BadZipFile):
                continue
        batches = sorted({str(Path(key).parent) for key in clips if Path(key).parent.name == "clips"})
        return dict(
            clips=clips,
            results=results,
            axes=sorted(axes),
            batches=batches,
            ready=self.cli.is_file() and self.python.is_file(),
        )

    def status(self):
        with self.lock:
            return dict(**self.job, running=self.process is not None, logs=list(self.logs))

    def start(self, body):
        kind = body.get("kind")
        if kind not in ("demo", "record", "pilot", "calibrate", "evaluate"):
            raise ValueError("未知任务")
        token = datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:5]
        name = kind + "_" + token
        python = self.python
        args = [kind]
        source = body.get("source", "udp")
        if kind in ("record", "pilot"):
            duration = body.get("duration", 15)
            if (
                type(duration) != int
                or not 2 <= duration <= 120
                or source not in ("udp", "tcp", "ros2")
            ):
                raise ValueError("请检查录制方式与时长（2–120 秒）")
            args += ["--source", source, "--duration", str(duration), "--wait-timeout", "90"]
            if source == "ros2":
                python = Path(sys.executable)
            else:
                port = body.get("port", 9000 if source == "udp" else 8000)
                if type(port) != int or not 1024 <= port <= 65535:
                    raise ValueError("端口必须在 1024–65535 之间")
                args += ["--port", str(port)]
                if source == "tcp" and body.get("wireless") is True:
                    args += ["--host", "0.0.0.0"]
            if kind == "record":
                label = body.get("label", "")
                if not isinstance(label, str) or len(label) > 60 or (label and not label.isprintable()):
                    raise ValueError("请输入有效片段名")
                if label.strip():
                    args += ["--label", label.strip()]
                side = body.get("side")
                if side in ("left", "right"):
                    args += ["--static-side", side]
        if kind in ("record", "demo"):
            name += ".npz"
        if kind in ("evaluate", "calibrate"):
            cat = self.catalog()
            key = body.get("input")
            if not isinstance(key, str) or not (
                key in cat["clips"] or kind == "evaluate" and key in cat["batches"]
            ):
                raise ValueError("请选择有效录制")
            args += ["--input", str(self.data / key)]
            if kind == "calibrate":
                name += ".json"
            else:
                pairs = body.get("pairs")
                if (
                    not isinstance(pairs, list)
                    or not 1 <= len(pairs) <= 4
                    or any(p not in PAIRS for p in pairs)
                ):
                    raise ValueError("请选择手型组合")
                args += ["--pairs", *pairs]
                axes = body.get("axes")
                if axes:
                    if axes not in cat["axes"]:
                        raise ValueError("标定不存在")
                    args += ["--calibration", str(self.data / axes)]
        if not self.cli.is_file() or not python.is_file():
            raise ValueError("请检查 MORLA_WS 和 MORLA_BIMANUAL_PYTHON，默认使用仓库 .venv/bin/python")
        with self.lock:
            if self.process:
                raise HTTPException(409, "已有任务运行中")
            env = os.environ.copy()
            if source != "ros2" or kind not in ("record", "pilot"):
                env.pop("PYTHONPATH", None)
            self.process = subprocess.Popen(
                [str(python), "-u", str(self.cli), *args, "--output", str(self.data / name)],
                env=env,
                cwd=self.root,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf8",
                errors="replace",
                start_new_session=True,
            )
            self.job = dict(kind=kind, output=name, stopping=False)
            self.logs.clear()
            threading.Thread(target=self._watch, args=(self.process,), daemon=True).start()
        return self.status()

    def _watch(self, proc):
        with proc.stdout:
            for line in proc.stdout:
                with self.lock:
                    self.logs.append(line.strip().replace("\a", "")[:600])
        code = proc.wait()
        with self.lock:
            self.job["code"] = code
            self.process = None

    def stop(self, closing=False):
        with self.lock:
            proc = self.process
            if proc and not self.job["stopping"]:
                self.job["stopping"] = True
                proc.send_signal(signal.SIGINT)
        if closing and proc:
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        return self.status()

    def motion(self, key, pair):
        cat = self.catalog()
        if key in cat["clips"]:
            pair = "raw"
        elif (
            key not in cat["results"]
            or pair not in PAIRS
            or not any(row["pair"] == pair for row in cat["results"][key]["rows"])
        ):
            raise ValueError("未找到所选配对")
        path = self.data / key
        if pair != "raw":
            path = path / "result.npz"
        if path.resolve() != path:
            raise ValueError("无效路径")
        with self.viewer:
            r = subprocess.run(
                [str(self.python), str(self.root / "tools/bimanual_motion.py"), str(path), pair],
                cwd=self.root,
                capture_output=True,
                timeout=120,
                env={k: v for k, v in os.environ.items() if k != "PYTHONPATH"},
            )
        if r.returncode:
            raise ValueError(r.stderr.decode(errors="replace")[-320:])
        return Response(r.stdout, media_type="application/json", headers={"Content-Encoding": "gzip"})


def hand_router(service):
    api = APIRouter(prefix="/hands")
    lab = HandLab()
    service.hand_lab = lab

    @api.get("/catalog")
    def catalog():
        return lab.catalog()

    @api.get("/job")
    def job():
        return lab.status()

    @api.post("/start")
    def start(body: dict):
        try:
            return lab.start(body)
        except (ValueError, OSError) as exc:
            raise HTTPException(422, str(exc)) from exc

    @api.post("/stop")
    def stop():
        return lab.stop()

    @api.get("/motion")
    def motion(key: str, pair: str = "raw"):
        try:
            return lab.motion(key, pair)
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            raise HTTPException(422, str(exc)) from exc

    @api.get("/file/{name}")
    def file(name: str, key: str):
        cat = lab.catalog()
        if name == "raw.npz" and key in cat["clips"]:
            path = lab.data / key
        elif name in FILES and key in cat["results"]:
            path = lab.data / key / name
        elif (
            name == "clips.csv"
            and any(str(Path(x).parent) == key for x in cat["results"])
            and key != "."
        ):
            path = lab.data / key / name
        else:
            raise HTTPException(404)
        if path.resolve() != path or not path.is_file():
            raise HTTPException(404)
        if name == "report.html":
            html = path.read_text(encoding="utf8")
            for asset in ("summary.csv", "frames.csv", "curves.png", "meta.json"):
                html = html.replace(f'href="{asset}"', f'href="{asset}?key={quote(key, safe="")}"')
            return Response(
                html,
                media_type="text/html",
                headers={
                    "Content-Security-Policy": "sandbox allow-scripts allow-downloads; default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'"
                },
            )
        return FileResponse(
            path,
            filename=None if name in ("report.html", "curves.png") else path.name,
            headers={
                "Content-Security-Policy": "sandbox allow-scripts; default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'"
            },
        )

    return api
