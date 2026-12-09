#!/usr/bin/env python3
"""Plot wheel-leg sweep CSVs and fit the fundamental response at held frequencies."""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt


JOINTS = ("left_hip", "left_knee", "right_hip", "right_knee")
TRACE = "/wheel_leg/sweep/"
VOLTAGES = ("/chassis/voltage", "/chassis/supercap/voltage", "/chassis/buffercap/voltage")


@dataclass
class Run:
    number: int
    time: np.ndarray
    feedback_time: np.ndarray
    state: np.ndarray
    frequency: np.ndarray
    envelope: np.ndarray
    selected: tuple[int, ...]
    open_loop: bool
    limited: np.ndarray
    position: np.ndarray
    target: np.ndarray
    velocity: np.ndarray
    torque: np.ndarray
    command: np.ndarray
    voltage: np.ndarray


def load_run(path: Path, number: int | None) -> Run:
    rows = []
    current = 0
    complete = False
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            run_number = int(row[TRACE + "run_id"])
            if not run_number or (number is not None and run_number != number):
                continue
            if run_number != current:
                current = run_number
                rows = []
                complete = False
            state = int(row[TRACE + "state"])
            if state and not complete:
                rows.append(row)
                complete = state in (5, 6)
            if complete and number is not None:
                break
    if not rows:
        raise ValueError(f"No samples for run {number if number is not None else 'latest'} in {path}")

    def columns(names):
        return np.array([[float(row[name]) for name in names] for row in rows])

    def joint_columns(path_template):
        return columns([path_template.format(joint=joint) for joint in JOINTS])

    def trace(name):
        return columns([TRACE + name])[:, 0]

    time = columns(["/predefined/timestamp"])[:, 0]
    time_origin = time[0]
    feedback_ns = np.array(
        [
            [int(row[f"/wheel_leg/{joint}_joint/feedback_steady_ns"]) for joint in JOINTS]
            for row in rows
        ],
        dtype=np.int64,
    )
    feedback_time = (feedback_ns - round(time_origin * 1e9)) * 1e-9
    feedback_time[feedback_ns == 0] = np.nan
    # Invert the drive torque sign to match the model position and velocity signs.
    return Run(
        number=current,
        time=time - time_origin,
        feedback_time=feedback_time,
        state=trace("state"),
        frequency=trace("frequency_hz"),
        envelope=trace("envelope"),
        selected=tuple(
            i for i, joint in enumerate(JOINTS) if int(rows[0][f"{TRACE}{joint}_joint/selected"])
        ),
        open_loop=bool(trace("torque_open_loop")[0]),
        limited=np.any(joint_columns(TRACE + "{joint}_joint/limited") != 0, axis=1),
        position=columns([f"/wheel_leg/state/position[{i}]" for i in range(4)]),
        target=joint_columns(TRACE + "{joint}_joint/target_angle"),
        velocity=columns([f"/wheel_leg/state/velocity[{i}]" for i in range(4)]),
        torque=-joint_columns("/wheel_leg/{joint}_joint/torque"),
        command=-joint_columns("/wheel_leg/{joint}_joint/control_torque"),
        voltage=columns(VOLTAGES),
    )


def plot_time(run: Run, path: Path):
    fig, axes = plt.subplots(5, 3, figsize=(13, 10), sharex=True, layout="constrained")
    mode = "torque open loop" if run.open_loop else "position PD"
    fig.suptitle(f"Wheel-leg sweep · run {run.number} · {mode}")
    for i, joint in enumerate(JOINTS):
        angle, speed, torque = axes[i]
        angle.plot(run.time, run.position[:, i], label="Feedback")
        angle.plot(run.time, run.target[:, i], linestyle="--", label="Target")
        angle.set_ylabel(joint.replace("_", " "))
        speed.plot(run.time, run.velocity[:, i])
        torque.plot(run.time, run.torque[:, i], label="Feedback")
        torque.plot(run.time, run.command[:, i], linestyle="--", label="Command")

    for ax, title in zip(axes[0], ("Angle (rad)", "Velocity (rad/s)", "Torque (N·m)")):
        ax.set_title(title)
    axes[0, 0].legend(loc="best")
    axes[0, 2].legend(loc="best")
    for i, label in enumerate(("Bus (V)", "Supercap (V)", "Buffercap (V)")):
        axes[-1, i].plot(run.time, run.voltage[:, i])
        axes[-1, i].set_ylabel(label)
        axes[-1, i].set_xlabel("Time since arming (s)")
    for ax in axes.flat:
        ax.grid(alpha=0.3)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def phasor(time, data, frequency):
    phase = 2 * np.pi * frequency * time
    design = np.column_stack((np.cos(phase), np.sin(phase), np.ones_like(time), time))
    coef, _, rank, _ = np.linalg.lstsq(design, data, rcond=None)
    return coef[0] - 1j * coef[1] if rank == 4 else np.full(data.shape[1:], np.nan + 0j)


def fit_steps(run: Run, discard_cycles: float):
    rows = np.flatnonzero(run.state == 3)
    steps = np.split(rows, 1 + np.flatnonzero(np.diff(run.frequency[rows])))
    output = {"angle": run.position}
    if run.open_loop:
        output.update(velocity=run.velocity, torque=run.torque)
    command = run.command if run.open_loop else run.target
    fits = {}
    for step in steps:
        if not len(step):
            continue
        frequency = run.frequency[step[0]]
        steady = step[run.envelope[step] >= 1.0 - 1e-9]
        if frequency <= 0 or len(steady) < 4:
            continue
        start = max(run.time[steady[0]], run.time[step[0]] + discard_cycles / frequency)
        cycles = math.floor((run.time[steady[-1]] - start) * frequency + 1e-9)
        if cycles < 1:
            continue
        end = start + cycles / frequency
        window = steady[(run.time[steady] >= start) & (run.time[steady] < end)]
        if len(window) < 4 or run.limited[window].any():
            continue
        input_signal = phasor(run.time[window] - start, command[window][:, run.selected], frequency)
        response = np.full((len(output), len(JOINTS)), np.nan + 0j)
        for i in range(len(JOINTS)):
            feedback = run.feedback_time[steady, i]
            valid = steady[(feedback >= start) & (feedback < end)]
            time, indices = np.unique(run.feedback_time[valid, i], return_index=True)
            if len(time) < 4 or time[-1] - time[0] < 0.8 / frequency:
                continue
            samples = np.column_stack([series[valid[indices], i] for series in output.values()])
            response[:, i] = phasor(time - start, samples, frequency)
        fits[frequency] = input_signal, response
    return fits


def frequency_response(run: Run, paired: Run | None, discard_cycles: float):
    if len(run.selected) == 2 and paired is None:
        print("For a two-axis frequency response, provide a second independent trial with --paired-csv.")
        return []
    if paired and (
        len(run.selected) != 2 or run.selected != paired.selected or run.open_loop != paired.open_loop
    ):
        raise ValueError("The two trials must sweep the same hip/knee pair in the same control mode")
    primary = fit_steps(run, discard_cycles)
    secondary = fit_steps(paired, discard_cycles) if paired else {}
    frequencies = primary.keys() & secondary.keys() if paired else primary.keys()
    channels = ("angle", "velocity", "torque") if run.open_loop else ("angle",)
    results = []
    for f in sorted(frequencies):
        command, response = primary[f]
        if not np.isfinite(command).all():
            continue
        if paired:
            paired_command, paired_response = secondary[f]
            matrix = np.vstack((command, paired_command))
            if not np.isfinite(matrix).all() or np.linalg.cond(matrix) > 100:
                continue
            response = np.linalg.solve(matrix, np.vstack((response.ravel(), paired_response.ravel())))
            response = response.reshape(len(run.selected), len(channels), len(JOINTS))
        else:
            if abs(command[0]) < 1e-9:
                continue
            response = (response / command[0])[None, ...]
        targets = run.selected if paired else range(len(JOINTS))
        for i, source in enumerate(run.selected):
            for j, channel in enumerate(channels):
                for target in targets:
                    gain = response[i, j, target]
                    if np.isfinite(gain):
                        results.append((f, channel, JOINTS[source], JOINTS[target], gain))
    return results


def plot_response(results, path: Path, table_path: Path, open_loop: bool):
    series = defaultdict(list)
    with table_path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ("frequency_hz", "response", "input_joint", "output_joint", "magnitude", "phase_deg")
        )
        for f, channel, source, target, gain in results:
            magnitude, phase = abs(gain), np.angle(gain, deg=True)
            writer.writerow((f, channel, source, target, magnitude, phase))
            series[channel, f"{source} → {target}"].append((f, magnitude, phase))

    channels = tuple(dict.fromkeys(channel for channel, _ in series))
    fig, axes = plt.subplots(
        len(channels), 2, squeeze=False, figsize=(12, 3.6 * len(channels)), layout="constrained"
    )
    units = {
        "angle": "rad/(N·m)" if open_loop else "rad/rad",
        "velocity": "(rad/s)/(N·m)",
        "torque": "(N·m)/(N·m)",
    }
    for i, channel in enumerate(channels):
        magnitude_ax, phase_ax = axes[i]
        for (kind, label), points in series.items():
            if kind != channel:
                continue
            frequencies, magnitudes, phases = np.array(points).T
            magnitude_db = 20 * np.log10(np.maximum(magnitudes, 1e-15))
            magnitude_ax.semilogx(frequencies, magnitude_db, "o-", label=label)
            phase_ax.semilogx(frequencies, phases, "o-")
        magnitude_ax.set_ylabel(f"{channel.title()} gain (dB re {units[channel]})")
        phase_ax.set_ylabel("Phase (deg)")
        magnitude_ax.legend(loc="best", fontsize="small")
        for ax in axes[i]:
            ax.set_xlabel("Frequency (Hz)")
            ax.grid(alpha=0.3)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path)
    parser.add_argument("--run-id", type=int, help="Use the latest run when omitted")
    parser.add_argument(
        "--paired-csv", type=Path, help="Independent hip/knee trial at the same pose and gains"
    )
    parser.add_argument("--paired-run-id", type=int, help="Run number in --paired-csv")
    parser.add_argument(
        "--discard-cycles", type=float, default=1.0,
        help="Ignore this many cycles at each frequency step",
    )
    args = parser.parse_args()
    if not math.isfinite(args.discard_cycles) or args.discard_cycles < 0:
        parser.error("--discard-cycles must be finite and non-negative")
    if args.paired_run_id is not None and args.paired_csv is None:
        parser.error("--paired-run-id requires --paired-csv")

    try:
        run = load_run(args.csv_path, args.run_id)
        paired = load_run(args.paired_csv, args.paired_run_id) if args.paired_csv else None
        prefix = args.csv_path.with_name(f"{args.csv_path.stem}_run{run.number}")
        time_plot = prefix.with_name(prefix.name + "_time.png")
        plot_time(run, time_plot)
        print(time_plot)
        results = frequency_response(run, paired, args.discard_cycles)
        if results:
            response_plot = prefix.with_name(prefix.name + "_response.png")
            response_table = prefix.with_name(prefix.name + "_response.csv")
            plot_response(results, response_plot, response_table, run.open_loop)
            print(response_plot, response_table, sep="\n")
        elif len(run.selected) == 1 or paired:
            print("No usable frequency plateaus after excluding transients and limited samples.")
    except (KeyError, OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
