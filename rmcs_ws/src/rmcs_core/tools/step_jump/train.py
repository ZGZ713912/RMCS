"""Kaiser offline experiment. Classes: reject, single riser, two visible risers."""

import json
import math
from pathlib import Path

import torch
import torch.nn.functional as F
from torch import nn


class Detector(nn.Module):
    def __init__(self):
        super().__init__()
        self.image = nn.Sequential(
            nn.Conv2d(2, 16, 5, 2, 2),
            nn.ReLU(),
            nn.Conv2d(16, 32, 3, 2, 1),
            nn.ReLU(),
            nn.Conv2d(32, 48, 3, 2, 1),
            nn.ReLU(),
        )
        self.pose = nn.Sequential(nn.Linear(5, 32), nn.ReLU(), nn.Linear(32, 96))
        self.head = nn.Sequential(
            nn.Flatten(), nn.Linear(48 * 10 * 8, 96), nn.ReLU(), nn.Linear(96, 4)
        )

    def forward(self, raw, pose):
        # 480 rows x 640 columns, clockwise portrait. Preserve valid fractions.
        depth = raw.transpose(1, 2).flip(2).unsqueeze(1)
        valid = ((depth >= 0.25) & (depth <= 2.5)).float()
        coverage = F.avg_pool2d(valid, 8)
        pooled = F.avg_pool2d(depth.nan_to_num() * valid, 8) / coverage.clamp_min(
            1 / 64
        )
        features = self.image(torch.cat((pooled, coverage), 1))
        scale, bias = self.pose(pose).unsqueeze(-1).unsqueeze(-1).chunk(2, 1)
        return self.head(features * (1 + scale) + bias)


def render(batch):
    # Ray intersections with floor, treads, risers, slopes and walls.
    def rand(a, b):
        return torch.empty(batch, 1, 1, device="cuda").uniform_(a, b)

    kind = torch.randint(0, 10, (batch, 1, 1), device="cuda")
    distance = rand(0.8, 2.15)
    h, pitch, yaw = rand(0.44, 0.56), rand(0.23, 0.50), rand(-0.2, 0.2)
    normal = rand(-0.17, 0.17)
    u = torch.arange(640, device="cuda")[None, None, :]
    v = torch.arange(480, device="cuda")[None, :, None]
    z = (319.5 - u) / 320 * math.tan(math.radians(67.9 / 2))
    y = (v - 239.5) / 240 * math.tan(math.radians(45.3 / 2))
    down = pitch.sin() - z * pitch.cos()
    fwd = pitch.cos() + z * pitch.sin()
    x = fwd * yaw.cos() - y * yaw.sin()
    lateral = fwd * yaw.sin() + y * yaw.cos()
    ray = x + lateral * normal
    origin = 0.109 + 0.044 * normal
    rise = torch.where(
        kind == 2, 0.05, torch.where(kind == 3, 0.28, rand(0.182, 0.218))
    )
    front = (distance - origin) / ray
    floor = h / down.clamp_min(0.001)
    top = (h - rise) / down.clamp_min(0.001)
    depth = torch.maximum(front, top)
    second = (distance + rand(0.62, 0.91) - origin) / ray
    depth = torch.where(
        kind >= 6,
        torch.minimum(
            depth, torch.maximum(second, (h - 2 * rise) / down.clamp_min(0.001))
        ),
        depth,
    )
    depth = torch.where(
        kind == 0,
        floor,
        torch.where(
            kind == 1,
            (h + 0.22 * (distance - origin)) / (down + 0.22 * ray).clamp_min(0.001),
            depth,
        ),
    )
    depth = torch.where(
        kind == 8,
        front,
        torch.where(
            kind == 9, torch.maximum(front, (h - 0.10) / down.clamp_min(0.001)), depth
        ),
    )
    depth = torch.minimum(depth, floor)
    noise = torch.randn_like(depth) * (0.002 + 0.003 * depth.square())
    depth = (depth + noise).masked_fill(torch.rand_like(depth) < rand(0.01, 0.18), 0)
    depth = depth.masked_fill((depth < 0.25) | (depth > 2.5), 0)
    pose = torch.cat([pitch.sin(), pitch.cos(), yaw.sin(), yaw.cos(), h], 1).squeeze(2)
    pose += 0.008 * torch.randn_like(pose)
    label = ((kind >= 4) & (kind < 8)).long() + (
        (kind >= 6) & (kind < 8) & (second[:, 239:240, 319:320] < 2.35)
    ).long()
    return depth, pose, label.flatten(), distance.flatten()


def metrics(output, label, distance):
    pred = output[:, :3].argmax(1)
    return {
        "confusion": torch.bincount(label * 3 + pred, minlength=9).view(3, 3).tolist(),
        "mae_m": (output[:, 3] - distance).abs()[label > 0].mean().item(),
    }


if __name__ == "__main__":
    torch.manual_seed(42)
    model = Detector().cuda()
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.001)
    for i in range(1, 4201):
        depth, pose, label, distance = render(24)
        if i == 3200:
            optimizer.param_groups[0]["lr"] = 0.0002
        output = model(depth, pose)
        keep = label > 0
        loss = F.cross_entropy(output[:, :3], label) + 4 * F.smooth_l1_loss(
            output[keep, 3], distance[keep], beta=0.08, reduction="sum"
        ) / keep.sum().clamp_min(1)
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        if i % 100 == 0:
            print(i, loss.item(), flush=True)
            torch.save(model.state_dict(), "detector.pt")
    with torch.no_grad():
        model.eval()
        rows = []
        for _ in range(40):
            depth, pose, label, distance = render(24)
            rows.append(
                (model(depth, pose), model(depth, pose.roll(1, 0)), label, distance)
            )
        good, shuffled, label, distance = map(torch.cat, zip(*rows))
        results = {
            "fused": metrics(good, label, distance),
            "shuffled": metrics(shuffled, label, distance),
        }
        Path("synthetic.json").write_text(json.dumps(results, indent=2))
        print(results)
