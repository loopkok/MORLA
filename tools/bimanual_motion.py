"""Export world-space joint chains for the browser, isolated from the ROS interpreter."""

import contextlib
import gzip
import json
import sys
from pathlib import Path

import numpy as np
from bimanual_cli import clips
from bimanual.evaluate import human_geometry
from bimanual.replay import HandReplay


def motion(path, pair):
    if pair == "raw":
        _, data = clips.load_clip(path)
        human = human_geometry(data)
        times, segments = data["time_s"], data["segment"]
        scene = None
    else:
        with np.load(path, allow_pickle=False) as data:
            human = data["human_points"]
            times, segments = data["time_s"], data["segment"]
            scene = HandReplay(data, pair)
    # Bound transfer on long recordings, keeping both sides of every gap.
    idx = np.arange(len(times))
    if len(idx) > 5400:
        cuts = np.flatnonzero(np.diff(segments))
        idx = np.unique(np.r_[np.linspace(0, len(times) - 1, 5400, dtype=int), cuts, cuts + 1])
    output = dict(
        t=times[idx].tolist(),
        segment=segments[idx].tolist(),
        index=idx.tolist(),
        human=human[idx].round(5).tolist(),
    )
    if scene:
        # Follow each tip's actual kinematic ancestry, including coupled Gaia joints.
        m = scene.model
        paths = []
        for site in scene.site_ids:
            body = m.site_bodyid[site]
            chain = []
            while body:
                chain.extend(range(m.body_jntadr[body], m.body_jntadr[body] + m.body_jntnum[body]))
                body = m.body_parentid[body]
            paths.append(chain[::-1])
        frames = []
        for frame in idx:
            delta = scene.set_frame(frame)
            if not np.isfinite(delta) or delta > 0.001:
                raise ValueError("回放与录制模型不匹配，请重新评估")
            frames.append(
                [
                    np.vstack(
                        (
                            scene.root_xyz[frame, k // 5],
                            scene.data.xanchor[chain],
                            scene.tips[frame, k // 5, k % 5],
                        )
                    )
                    .round(5)
                    .tolist()
                    for k, chain in enumerate(paths)
                ]
            )
        output["robot"] = frames
    return output


if __name__ == "__main__":
    with contextlib.redirect_stdout(sys.stderr):
        result = motion(Path(sys.argv[1]), sys.argv[2])
    sys.stdout.buffer.write(
        gzip.compress(
            json.dumps(result, separators=(",", ":"), allow_nan=False).encode(), compresslevel=3
        )
    )
