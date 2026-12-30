import sys
import time
from pathlib import Path
from types import SimpleNamespace

from fastapi import FastAPI
from fastapi.testclient import TestClient
import pytest

from morla_web_manager.bimanual_api import hand_router


@pytest.fixture
def hands(tmp_path):
    service = SimpleNamespace()
    app = FastAPI()
    app.include_router(hand_router(service))
    lab = service.hand_lab
    lab.data = tmp_path / "recordings"
    lab.python = Path(sys.executable)
    try:
        with TestClient(app) as client:
            yield client, lab
    finally:
        lab.stop(closing=True)


def test_reject_invalid_inputs_and_paths(hands, tmp_path):
    client, lab = hands
    for body in (
        {"kind": "replay"},
        {"kind": "record", "duration": 10000},
        {"kind": "pilot", "port": 1},
        {"kind": "evaluate", "input": "../data.npz", "pairs": ["XX"]},
    ):
        assert client.post("/hands/start", json=body).status_code == 422
    outside = tmp_path / "secret.npz"
    outside.write_text("private")
    lab.data.mkdir()
    (lab.data / "external.npz").symlink_to(outside)
    for path in ("external.npz", "../secret.npz"):
        assert client.get("/hands/file/raw.npz", params=dict(key=path)).status_code == 404
        assert client.get("/hands/motion", params=dict(key=path)).status_code == 422


def test_demo_and_job_exclusion(hands):
    client, lab = hands
    response = client.post("/hands/start", json={"kind": "demo"})
    name = response.json()["output"]
    assert client.post("/hands/start", json={"kind": "demo"}).status_code == 409
    for _ in range(160):
        job = client.get("/hands/job").json()
        if not job["running"]:
            break
        time.sleep(0.05)
    assert job["code"] == 0, job
    clip = client.get("/hands/catalog").json()["clips"][name]
    assert clip["synthetic"] and clip["quality"]["paired_frames"] == 60
    assert (
        client.get("/hands/file/raw.npz", params=dict(key=name)).content
        == (lab.data / name).read_bytes()
    )
    assert (
        client.post(
            "/hands/start", json={"kind": "evaluate", "input": name, "pairs": ["bad"]}
        ).status_code
        == 422
    )
