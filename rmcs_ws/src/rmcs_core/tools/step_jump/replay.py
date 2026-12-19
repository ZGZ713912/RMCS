"""Offline D435i diagnostic only. Fit ground as pose proxy, never label it as IMU."""

import argparse
import json
import sqlite3
from pathlib import Path

import numpy as np


def read(path):
    c = sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)
    try:
        ids = {n: i for i, n in c.execute("select id,name from topics")}
        prefix = "/device_0/sensor_0/"

        def text(key):
            blob = c.execute(
                "select data from messages where topic_id=? limit 1",
                (ids[prefix + key],),
            ).fetchone()[0]
            return blob[8:-1].decode()

        calibration = text("Depth_0/camera_info")
        expected = "width=640;height=480;fx=385.09375;ppx=322.519379;fy=385.09375;ppy=244.709396"
        if (
            not calibration.startswith(expected)
            or abs(float(text("option/Depth_Units/value")) - 0.001) > 1e-8
        ):
            raise ValueError("Unexpected intrinsics or scale")
        stream = ids[prefix + "Depth_0/image/data"]
        for ts, blob in c.execute(
            "select timestamp,data from messages where topic_id=? order by timestamp",
            (stream,),
        ):
            if len(blob) != 614452 or b"mono16" not in blob[:52]:
                raise ValueError("Unexpected ROS image encoding")
            yield ts, np.frombuffer(blob, dtype="<u2", offset=52).reshape(480, 640)
    finally:
        c.close()


x, y = np.meshgrid(
    (np.arange(640) - 322.519379) / 385.09375, (np.arange(480) - 244.709396) / 385.09375
)


def align(d):
    z = d * 0.001
    # Fit near ground only, without assuming a fixed bag pitch or real IMU.
    crop = z[345::4, 185:455:4]
    keep = (crop > 0.25) & (crop < 1.2)
    if keep.sum() < 180:
        return
    pt = np.stack([crop * x[345::4, 185:455:4], crop * y[345::4, 185:455:4], crop], 2)[
        keep
    ]
    for _ in range(3):
        n = np.linalg.lstsq(pt, np.ones(len(pt)), rcond=None)[0]
        h = 1 / np.linalg.norm(n)
        n *= h
        pt = pt[abs(pt @ n - h) < 0.012]
        if len(pt) < 120:
            return
    if n[1] < 0.72 or h < 0.13 or h > 0.72:
        return

    # D435i rays resampled onto portrait Gemini nominal FOV (no extrapolation).
    u = (
        322.519379
        + (239.5 - np.arange(480)) / 240 * np.tan(np.deg2rad(45.3 / 2)) * 385.09375
    )
    v = (
        244.709396
        + (np.arange(640) - 319.5) / 320 * np.tan(np.deg2rad(67.9 / 2)) * 385.09375
    )
    raw = d[
        v.clip(0, 479).round().astype(int)[None, :], u.round().astype(int)[:, None]
    ].copy()
    raw[:, (v < 0) | (v > 479)] = 0
    return raw, [n[2], np.hypot(n[0], n[1]), 0.0, 1.0, h]


def prepare(root, reference):
    records = json.loads(reference.read_text())
    samples = []
    for name, rows in records.items():
        k = 1 if "单级" in name else 2 if "双级" in name else 0
        for i, (_, image) in enumerate(read(root.resolve() / name)):
            if i % 4:
                continue
            frame = align(image)
            if frame is not None:
                samples.append((*frame, k, rows[i][2] or 0.0, name))
    np.savez_compressed(
        "replay.npz",
        **dict(
            zip(["depth", "pose", "kind", "ref", "bag"], map(np.array, zip(*samples)))
        ),
    )


def evaluate():
    from train import Detector, torch

    model = Detector().cuda()
    model.load_state_dict(torch.load("detector.pt", weights_only=True))
    data = np.load("replay.npz")
    raw, pose = [
        torch.tensor(data[key], device="cuda", dtype=torch.float32)
        for key in ("depth", "pose")
    ]
    with torch.no_grad():
        result = torch.cat(
            [model(d * 0.001, p) for d, p in zip(raw.split(32), pose.split(32))]
        )
    prob = result[:, :3].softmax(1).cpu().numpy()
    dist = result[:, 3].cpu().numpy()
    ref = data["ref"]
    for k in range(3):
        mask = data["kind"] == k
        print(
            k,
            mask.sum(),
            np.bincount(prob[mask].argmax(1), minlength=3),
            "p>0.9",
            (prob[mask, 0] < 0.1).sum(),
        )
    m = (data["kind"] > 0) & (ref >= 0.8) & (ref <= 1.3)
    print(
        "geometry matches",
        m.sum(),
        "median disagreement (m)",
        np.median(abs(dist[m] - 0.109 - ref[m])),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--prepare", type=Path, nargs=2)
    args = parser.parse_args()
    if args.prepare:
        prepare(*args.prepare)
    else:
        evaluate()
