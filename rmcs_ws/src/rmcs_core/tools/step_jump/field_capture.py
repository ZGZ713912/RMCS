"""640x480 optical-Z raycasting at 30 Hz along paired field routes."""

import numpy as np
import torch
import torch.nn.functional as F
import warp as wp
from field_map import mesh


@wp.kernel
def capture(
    scene: wp.uint64, basis: wp.array2d(dtype=wp.vec3), out: wp.array3d(dtype=float)
):
    i, v, u = wp.tid()
    y = (float(v) - 239.5) * 0.41727 / 240.0
    z = (319.5 - float(u)) * 0.67324 / 320.0
    ray = basis[i, 1] + y * basis[i, 2] + z * basis[i, 3]
    norm = wp.length(ray)
    hit = wp.mesh_query_ray(scene, basis[i, 0], ray / norm, 2.5 * norm)
    out[i, v, u] = hit.t / norm if hit.result else 0.0


# (route, x, y, heading degrees, lateral jitter, start range). Rotation by 180
# around the field centre produces the opposite approach, with surveyed overrides.
routes = [
    ("single", -2.88, 8.025, 90, 0.43, 1.94),
    ("double", -4.78, 1.66, 0, 0.35, 1.74),
    ("lip", -3.825, 1.67, 180, 0.29, 1.48),
    ("tunnel", -0.151, 8.588, 0, 0.07, 1.94),
    ("ramp", -7.15, 4.31, 90, 0.27, 1.63),
    ("oblique", -6.83, 4.31, 62, 0.12, 1.52),
    ("down", -7.20, 4.81, -90, 0.16, 1.56),
    ("ribs", 6.34, 8.29, 0, 0.40, 1.82),
    ("barrier", 9.44, 5.22, 90, 0.40, 1.89),
    ("clutter", -10.82, 1.66, 180, 0.29, 1.68),
    ("descent", -4.78, 1.65, 180, 0.23, 1.55),
    ("open", -5.85, 3.88, 90, 0.32, 1.66),
    ("wall", -4.78, 9.14, 90, 0.23, 1.85),
]


def batch(scene, route, mirror, rng, plate=False, long=False, gate=False):
    name, x, y, angle, jitter, start = route
    if mirror:
        x, y, angle = -x, 3.34 - y, angle + 180
        if name in ("double", "descent"):
            x = 4.82
        if name == "lip":
            x = 3.875
        if name == "single":
            y = -4.685
        if name == "tunnel":
            y = -5.26
    if name == "tunnel" and rng.random() < 0.5:
        angle += 180
        x = 0.199 if not mirror else -0.199
    t = np.arange(31 if long else 16) / 30
    if long:
        start = 2.36 if name == "single" else 2.25
    d = start + rng.uniform(-0.11, 0.14) - rng.uniform(1.20, 1.78) * t
    if gate:
        d = (2.30 if long else start) - 1.5 * t
    a = np.deg2rad(angle)
    b = a + rng.uniform(-0.10, 0.10)
    X = x - d * np.cos(b)
    Y = y - d * np.sin(b)
    shift = rng.uniform(-jitter, jitter)
    X -= shift * np.sin(a)
    Y += shift * np.cos(a)
    floor = heights[
        np.rint((Y + 6.5) * 100).astype(int), np.rint((X + 15) * 100).astype(int)
    ]
    assert np.all(floor > -2.3), name
    yaw = rng.uniform(-0.23, 0.23) + rng.uniform(-0.42, 0.42) * t
    pitch = rng.uniform(0.21, 0.49) + 0.055 * np.sin(t * 4 + rng.uniform(0, 6.28))
    # Add measured velocity with persistent wheel scale error and sensor noise.
    velocity = -np.gradient(d) * 30 * rng.uniform(0.95, 1.05) + rng.normal(
        0, 0.03, len(t)
    )
    h = rng.uniform(0.46, 0.56) + 0.008 * np.sin(t * 10)
    c, s = np.cos(b + yaw), np.sin(b + yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    zero = t * 0
    # Camera offset from V3.2 gimbal pivots. Approximate vertical suspension bob.
    q = pitch - np.deg2rad(20)
    reach = 0.109 * np.cos(q) + 0.031 * np.sin(q)
    origin = np.stack(
        [
            X + reach * c - 0.044 * s,
            Y + reach * s + 0.044 * c,
            floor + h - 0.109 * np.sin(q),
        ],
        1,
    )
    basis = np.stack(
        [
            origin,
            np.stack([cp * c, cp * s, -sp], 1),
            np.stack([-s, c, zero], 1),
            np.stack([sp * c, sp * s, cp], 1),
        ],
        1,
    )
    raw = wp.empty((len(t), 480, 640), dtype=float, device="cuda")
    wp.launch(
        capture,
        raw.shape,
        inputs=[
            scene.id,
            wp.array(basis.astype("f"), dtype=wp.vec3, device="cuda"),
            raw,
        ],
        device="cuda",
    )
    wp.synchronize()
    depth = wp.to_torch(raw)
    if plate:
        # Stress case: extra 10 mm top skin above the 270 mm tunnel, no change to USD.
        extent = 0.35
        rel = (x - origin[:, 0])[:, None, None] * np.sign(np.cos(a))

        ypix = (torch.arange(480, device="cuda")[:, None] - 239.5) * 0.41727 / 240
        zpix = (319.5 - torch.arange(640, device="cuda")[None, :]) * 0.67324 / 320

        def ray(axis):
            v = torch.tensor(basis[:, :, axis], device="cuda", dtype=torch.float32)
            return (
                v[:, 1, None, None]
                + ypix * v[:, 2, None, None]
                + zpix * v[:, 3, None, None]
            )

        dx = ray(0) * np.sign(np.cos(a))
        dz = ray(2)
        entry = torch.tensor(rel, dtype=torch.float32, device="cuda") / dx
        z = torch.tensor(origin[:, 2] - floor, device="cuda", dtype=torch.float32)[
            :, None, None
        ]
        side = torch.tensor(origin[:, 1] - y, device="cuda", dtype=torch.float32)[
            :, None, None
        ]
        hit = torch.maximum(entry, (0.28 - z) / dz)
        keep = (
            (dz < 0)
            & (hit * dx <= entry * dx + extent)
            & (abs(side + ray(1) * hit) < 0.46)
            & (z + hit * dz >= 0.25)
            & ((depth == 0) | (hit < depth))
        )
        depth = torch.where(keep, hit, depth)
    depth = depth.transpose(1, 2).flip(2).unsqueeze(1)
    valid = (
        (depth >= 0.25)
        & (depth <= 2.50)
        & (torch.rand_like(depth) > rng.uniform(0.01, 0.15))
    ).float()
    noisy = depth + torch.randn_like(depth) * (0.002 + 0.003 * depth.square())
    weight = F.avg_pool2d(valid, 8)
    image = torch.cat(
        [F.avg_pool2d(valid * noisy, 8) / weight.clamp_min(1 / 64), weight], 1
    )
    pose = np.stack(
        [sp, cp, np.sin(yaw), np.cos(yaw), origin[:, 2] - floor, velocity], 1
    )
    pose += rng.normal(0, 0.006, pose.shape)
    if gate:
        mm = (noisy * valid * 1000).squeeze(1).flip(2).transpose(1, 2).contiguous()
        pose[:, 4] = 0.514 - 0.109 * np.sin(q)
        return mm.cpu().numpy().astype(np.uint16), pose.astype("f"), d.astype("f")
    return (
        image.half().cpu(),
        torch.tensor(pose, dtype=torch.float32),
        torch.tensor(d, dtype=torch.float32),
    )


if __name__ == "__main__":
    torch.manual_seed(17)
    rng = np.random.default_rng(17)
    heights = np.load("Collisions.npy")
    scene = mesh("Visual")
    for split, n in [
        ("train", 48),
        ("opposite", 16),
        ("margin", 16),
        ("extended", 72),
        ("approach", 32),
    ]:
        if split == "extended":
            rng = np.random.default_rng(521)
            torch.manual_seed(521)
        rows = []
        for i, route in enumerate(routes):
            if split in ("extended", "approach") and i not in (0, 1, 3, 4, 8):
                continue
            if split == "margin" and i != 3:
                continue
            for _ in range(2 * n if i == 3 and split == "train" else n):
                rows.append(
                    (
                        *batch(
                            scene,
                            route,
                            split not in ("train", "extended"),
                            rng,
                            split == "margin",
                            split in ("extended", "approach"),
                        ),
                        i,
                    )
                )
            print(split, route[0], len(rows), flush=True)
        img, pose, d, label = zip(*rows)
        torch.save(
            (torch.stack(img), torch.stack(pose), torch.stack(d), torch.tensor(label)),
            split + ".pt",
        )
