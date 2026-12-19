"""Summarize the opposite-route test and plot the sampled centre lines."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from field_capture import routes

data = json.loads(Path("field_metrics.json").read_text())
names = data["routes"]
assert [r[0] for r in routes] == names
fig = plt.figure(figsize=(15, 10), layout="constrained")
grid = fig.add_gridspec(2, 3, height_ratios=[1.3, 1])
map_ax = fig.add_subplot(grid[0, :2])
map_ax.imshow(
    np.load("Visual.npy"),
    origin="lower",
    extent=(-15, 15, -6.5, 10),
    vmin=-2.08,
    vmax=-1.12,
    cmap="cividis",
)
for i, (name, x, y, deg, _, start) in enumerate(routes):
    for mirror in (0, 1):
        a = np.deg2rad(deg + 180 * mirror)
        u, v = (x, y) if not mirror else (-x, 3.34 - y)
        c = "#ff8061" if mirror else "#75ffe1"
        map_ax.arrow(
            u - start * np.cos(a),
            v - start * np.sin(a),
            start * np.cos(a),
            start * np.sin(a),
            color=c,
            width=0.05,
            head_width=0.27,
            length_includes_head=True,
        )
        map_ax.text(
            u - start * np.cos(a),
            v - start * np.sin(a),
            str(i + 1),
            fontsize=9,
            color="white",
            bbox={"facecolor": "#13243b", "pad": 1, "alpha": 0.8},
        )
map_ax.set_title(
    "RMUC2027   /   training approaches in teal, opposite approaches in coral"
)
map_ax.set_xlabel("X (m)")
map_ax.set_ylabel("Y (m), levelled frame")
ax = fig.add_subplot(grid[0, 2])
curve = np.array(data["curve"])
ax.plot(curve[:, 0], curve[:, 1], label="Total", color="#166778")
ax.plot(curve[:, 0], curve[:, 2], label="Classification", color="#e0693d")
ax.set_title("Training minibatch loss")
ax.set_xlabel("Update")
ax.legend()
ax = fig.add_subplot(grid[1, :2])
m = np.array(data["results"]["normal"]["confusion"])
labels = [f"{i + 1}  {n}" for i, n in enumerate(names)]
ax.imshow(m, cmap="Blues", aspect="auto")
ax.set_yticks(range(len(names)), labels)
ax.set_xticks(range(len(names)), range(1, len(names) + 1))
ax.set_title("Opposite routes   /   rows are route labels, columns are predictions")
for (i, j), n in np.ndenumerate(m):
    if n:
        ax.text(
            j,
            i,
            str(n),
            ha="center",
            va="center",
            color="white" if n > m.max() / 2 else "#142b45",
            fontsize=9,
        )
ax = fig.add_subplot(grid[1, 2])
vals = [
    data["results"][n]["step_mae_m"] * 100
    for n in ["normal", "reset", "shuffle_pose", "gap", "gap_reset"]
]
bars = ax.barh(
    ["History", "Reset", "Pose shuffled", "4 missing", "Missing + reset"],
    vals,
    color=["#166778", "#879ab0", "#879ab0", "#166778", "#879ab0"],
)
ax.bar_label(bars, fmt="%.1f", padding=4)
ax.invert_yaxis()
ax.set_xlim(0, max(vals) * 1.14)
ax.set_title("First step range MAE (cm)")
fig.savefig("field_report.png", dpi=140)
