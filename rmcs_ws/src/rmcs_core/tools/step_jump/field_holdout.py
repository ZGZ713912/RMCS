"""Fresh trajectory seeds after model selection. Same map and route families."""

import json
from pathlib import Path

import field_capture as camera
import numpy as np
import torch
from field_map import mesh
from field_train import FieldNet, evaluate

torch.manual_seed(9251)
rng = np.random.default_rng(9251)
camera.heights = np.load("Collisions.npy")
scene = mesh("Visual")
net = FieldNet().cuda()
net.load_state_dict(torch.load("field_net.pt", weights_only=True))
net.eval()
results = {}
for split in ("short", "long"):
    rows = []
    for i, route in enumerate(camera.routes):
        if split == "long" and i not in (0, 1, 3, 4, 8):
            continue
        for _ in range(20):
            rows.append(
                (*camera.batch(scene, route, True, rng, long=split == "long"), i)
            )
    x, p, d, y = zip(*rows)
    data = tuple(torch.stack(t).float().cuda() for t in [x, p, d]) + (
        torch.tensor(y, device="cuda"),
    )
    results[split] = {
        mode: evaluate(net, data, mode)
        for mode in ["normal", "reset", "shuffle_pose", "gap", "gap_reset"]
    }
    print(
        split,
        {k: v for k, v in results[split]["normal"].items() if k != "confusion"},
        flush=True,
    )
Path("holdout.json").write_text(json.dumps(results, indent=2))
