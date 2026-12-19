"""Test the RMCS geometry, tracker and authorization gate on independent raycasts."""

from ctypes import CDLL, c_int, c_void_p

import field_capture as camera
import numpy as np
import torch
from field_map import mesh

replay = CDLL("./field_gate.so").replay_gate
replay.argtypes = [c_void_p, c_void_p, c_void_p, c_int, c_int, c_void_p]
replay.restype = None
torch.manual_seed(9252)
rng = np.random.default_rng(9252)
camera.heights = np.load("Collisions.npy")
scene = mesh("Visual")
for i, route in enumerate(camera.routes):
    trials = []
    for k in range(16):
        depth, pose, d = camera.batch(
            scene, route, True, rng, long=i in [0, 1, 3, 4, 8], gate=True
        )
        out = np.full(3, -1.0)
        replay(
            depth.ctypes.data,
            pose.ctypes.data,
            d.ctypes.data,
            len(d),
            200,
            out.ctypes.data,
        )
        trials.append(out)
    trials = np.array(trials)
    hit = trials[:, 1] > 0
    print(
        route[0],
        "windows",
        int((trials[:, 0] >= 0).sum()),
        "fire",
        int(hit.sum()),
        "actual distances",
        trials[hit, 1].round(3).tolist(),
        flush=True,
    )
