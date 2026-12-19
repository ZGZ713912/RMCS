"""Field-only fine-tuning. Split by approach, keep each trajectory intact."""

import json
from pathlib import Path

import torch
from field_capture import routes
from torch import nn
from torch.nn import functional as F
from train import Detector

N = len(routes)


class FieldNet(nn.Module):
    def __init__(self):
        super().__init__()
        base = Detector()
        base.load_state_dict(torch.load("detector.pt", weights_only=True))
        self.image = base.image
        self.pose = base.pose
        self.motion = nn.Linear(1, 96)
        self.height = nn.Conv2d(1, 16, 5, 2, 2)
        self.pool = nn.Sequential(
            nn.Flatten(), nn.Linear(48 * 10 * 8, 96), nn.ReLU(), nn.Dropout(0.15)
        )
        self.history = nn.GRU(96, 96, batch_first=True)
        self.head = nn.Linear(192, N + 1)

    def forward(self, x, p, reset=False):
        b, t = x.shape[:2]
        raw = x.flatten(0, 1)
        pose = p.flatten(0, 1)
        v = (39.5 - torch.arange(80, device=x.device)) * 0.67324 / 40
        up = v[:, None] * pose[:, 1, None, None] - pose[:, 0, None, None]
        h = ((raw[:, 0] * up + pose[:, 4, None, None]) * raw[:, 1]).clamp(-0.5, 0.6)
        z = self.image[1:](self.image[0](raw) + self.height(h[:, None]))
        scale, bias = (self.pose(pose[:, :5]) + self.motion(pose[:, 5:]))[
            :, :, None, None
        ].chunk(2, 1)
        z = self.pool(z * (1 + scale) + bias).view(b, t, 96)
        memory = self.history(z.reshape(-1, 1, 96) if reset else z)[0].reshape_as(z)
        return self.head(torch.cat((z, memory), 2))


def load(split):
    x, p, d, y = torch.load(split + ".pt", weights_only=True, map_location="cuda")
    return x.float(), p, d, y


@torch.no_grad()
def evaluate(model, data, mode):
    x, p, d, y = data
    if mode == "shuffle_pose":
        p = p.clone()
        p[:, :, :4] = p.roll(23, 0)[:, :, :4]
    if mode.startswith("gap"):
        x = x.clone()
        x[:, 9:13] = 0
    out = model(x, p, mode.endswith("reset"))
    region = slice(9, 13) if mode.startswith("gap") else slice(3, None)
    label = y[:, None].expand_as(d)[:, region]
    pred = out[:, region, :N].argmax(-1)
    error = (out[:, region, N] - d[:, region]).abs()
    step = label < 2
    confident = out[:, region, :N].softmax(-1)[:, :, :2].sum(-1) > 0.90
    cm = torch.bincount((label * N + pred).flatten(), minlength=N * N).reshape(N, N)
    runs = confident.unfold(1, 3, 1).all(-1).any(-1)
    near = step & (d[:, region] > 0.90) & (d[:, region] < 1.06)
    return {
        "near_count": int(near.sum()),
        "near_mae_m": float(error[near].mean()) if near.any() else None,
        "near_confident": int((near & confident).sum()),
        "false_clips": int((runs & (y >= 2)).sum()),
        "true_clips": int((runs & (y < 2)).sum()),
        "false_classes": torch.bincount(y[runs & (y >= 2)], minlength=N).tolist(),
        "accuracy": (pred == label).float().mean().item(),
        "detections": int((step & confident).sum()),
        "targets": int(step.sum()),
        "false": int((~step & confident).sum()),
        "negative": int((~step).sum()),
        "step_mae_m": float(error[step].mean()) if step.any() else None,
        "tunnel_mae_m": float(error[label == 3].mean()),
        "confusion": cm.tolist(),
    }


if __name__ == "__main__":
    torch.manual_seed(214)
    model = FieldNet().cuda()
    x, p, d, y = load("train")
    extended = load("extended")
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.0007)
    curve = []
    for i in range(3001):
        ix = torch.randint(len(x), (16,), device="cuda")
        start = i % 7
        a = x[ix, start : start + 10].clone()
        pose = p[ix, start : start + 10]
        truth = d[ix, start : start + 10]
        target = y[ix, None].expand_as(truth)
        if i >= 850:
            ex, ep, ed, ey = extended
            j = torch.randint(len(ex), (8,), device="cuda")
            crop = slice(i % 22, i % 22 + 10)
            a = torch.cat([a, ex[j, crop]])
            pose = torch.cat([pose, ep[j, crop]])
            truth = torch.cat([truth, ed[j, crop]])
            target = torch.cat([target, ey[j, None].expand(-1, 10)])
        if i == 2251:
            optimizer.param_groups[0]["lr"] = 0.00010
        if i > 2250:
            if i % 2:
                j = torch.randint(len(ex), (12,), device="cuda")
                a, pose, truth = ex[j].clone(), ep[j], ed[j]
                target = ey[j, None].expand_as(truth)
            else:
                a, pose, truth = x[ix].clone(), p[ix], d[ix]
                target = y[ix, None].expand_as(truth)
        if i % 3 == 0:
            a[:8, 4:7] = 0
        out = model(a, pose)
        score = F.cross_entropy(out[:, :, :N].flatten(0, 1), target.flatten())
        mask = (target < 2) | (target == 3)

        reg = F.smooth_l1_loss(out[:, :, N], truth, beta=0.06, reduction="none")
        loss = score + 4 * (reg * mask).sum() / mask.sum().clamp_min(1)
        if i > 2250:
            near = mask & (truth < 1.20)
            loss += 3 * (reg * near).sum() / near.sum().clamp_min(1)
            # Range consistency against noisy wheel motion over 100 ms.
            delta = out[:, 3:, N] - out[:, :-3, N] + pose[:, 3:, 5] * 0.1
            loss += 1.5 * (delta.abs() * mask[:, 3:]).mean()
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 2.0)
        optimizer.step()
        if i == 1700:
            optimizer.param_groups[0]["lr"] = 0.00015
        if i % 20 == 0:
            curve.append([i, float(loss.detach()), float(score.detach())])
            print(curve[-1], flush=True)
    torch.save(model.state_dict(), "field_net.pt")
    model.eval()
    test = load("opposite")
    result = {
        mode: evaluate(model, test, mode)
        for mode in ["normal", "reset", "shuffle_pose", "gap", "gap_reset"]
    }
    result["approach"] = evaluate(model, load("approach"), "normal")
    result["margin"] = evaluate(model, load("margin"), "normal")
    for k, r in result.items():
        print(k, {a: v for a, v in r.items() if a != "confusion"})
    Path("field_metrics.json").write_text(
        json.dumps(
            {"routes": [r[0] for r in routes], "curve": curve, "results": result},
            indent=2,
        )
    )
