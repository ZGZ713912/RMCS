"""Domain adaptation using whole-bag holdouts and weak geometry targets."""

import json

import numpy as np
import torch
from torch.nn import functional as F
from train import Detector, metrics, render


def adapt():
    torch.manual_seed(81)
    data = np.load("replay.npz")
    names = data["bag"]
    nonstep = data["kind"] == 0
    held = sorted(set(names[nonstep]))[::3]
    test = np.isin(names, held)
    train = nonstep & ~test
    ref = data["ref"]
    held += sorted(set(names[~nonstep]))[::3]
    candidate = (~nonstep) & (ref >= 0.8) & (ref <= 1.3)
    positive_train = candidate & ~np.isin(names, held)
    candidate &= np.isin(names, held)
    pos = torch.tensor(np.flatnonzero(positive_train), device="cuda")
    ranges = torch.tensor(ref + 0.109, device="cuda", dtype=torch.float32)
    raw, pose = [
        torch.tensor(data[key], device="cuda", dtype=torch.float32)
        for key in ("depth", "pose")
    ]
    raw *= 0.001
    model = Detector().cuda()
    model.load_state_dict(torch.load("detector.pt", weights_only=True))
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.00015)
    indices = torch.tensor(np.flatnonzero(train), device="cuda")
    for i in range(1001):
        if i in (0, 250, 500, 1000):
            with torch.no_grad():
                out = torch.cat(
                    [model(d, p) for d, p in zip(raw.split(32), pose.split(32))]
                )
                prob = 1 - out[:, :3].softmax(1)[:, 0].cpu().numpy()
                ref = data["ref"]

                err = abs(out[:, 3].cpu().numpy() - 0.109 - ref)
                print(
                    i,
                    "held negatives",
                    test.sum(),
                    "stair candidates",
                    candidate.sum(),
                    "median disagreement",
                    np.median(err[candidate]),
                    flush=True,
                )
                for cutoff in (0.5, 0.9):
                    positive = prob > cutoff
                    print(
                        cutoff,
                        (positive & test).sum(),
                        (positive & candidate).sum(),
                        "other stair frames",
                        (positive & ~nonstep & ~candidate & np.isin(names, held)).sum(),
                        flush=True,
                    )
                if i:
                    torch.save(model.state_dict(), f"adapted_{i}.pt")
        if i == 1000:
            break
        d, p, l, r = render(24)
        ix = indices[torch.randint(len(indices), (8,))]
        j = pos[torch.randint(len(pos), (4,))]
        ix = torch.cat((ix, j))
        out = model(torch.cat((d, raw[ix])), torch.cat((p, pose[ix])))
        keep = l > 0
        loss = F.cross_entropy(out[:32, :3], F.pad(l, (0, 8))) + 4 * F.smooth_l1_loss(
            out[:24, 3][keep], r[keep], beta=0.08, reduction="sum"
        ) / keep.sum().clamp_min(1)
        loss -= 0.25 * torch.log_softmax(out[-4:, :3], dim=1)[:, 1:].logsumexp(1).mean()
        loss += F.smooth_l1_loss(out[-4:, 3], ranges[j], beta=0.08)
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    with torch.no_grad():
        rows = []
        for _ in range(40):
            d, p, l, r = render(24)
            rows.append((model(d, p), model(d, p.roll(1, 0)), l, r))
        good, bad, label, dist = map(torch.cat, zip(*rows))
        print(
            json.dumps(
                {
                    "held": held,
                    "fused": metrics(good, label, dist),
                    "shuffled": metrics(bad, label, dist),
                },
                ensure_ascii=False,
            )
        )


if __name__ == "__main__":
    adapt()
