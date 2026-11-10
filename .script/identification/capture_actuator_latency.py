#!/usr/bin/env python3
"""Run one frozen software-start capture on the configured deployment host."""

import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys

REMOTE_CAPTURE = r'''
import csv
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import signal
import subprocess
import sys
import time

request = json.load(sys.stdin)
run = Path(request["runtime_output"])
lock = open("/tmp/rmcs-latency-capture.lock", "a")
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
executors = []
for proc in Path("/proc").iterdir():
    if not proc.name.isdecimal():
        continue
    try:
        args = (proc / "cmdline").read_bytes().split(b"\0")
        if args and (args[0] == b"rmcs_executor" or args[0].endswith(b"/rmcs_executor")):
            executors.append({"pid": int(proc.name), "argv": [a.decode(errors="replace") for a in args if a]})
    except OSError:
        pass
if executors:
    raise SystemExit("An executor is already running; inspect and stop that instance before capture: " + json.dumps(executors))
if run.exists():
    raise SystemExit("Capture directory already exists: " + str(run))
set_robot = Path("/usr/local/bin/set-robot")
if not set_robot.is_file():
    raise SystemExit("Remote set-robot is missing")
actual_binaries = {}
for relative, expected in request["binary_sha256"].items():
    prefix = "rmcs_ws/install/"
    if not relative.startswith(prefix):
        raise SystemExit("Invalid binary path in manifest")
    path = Path("/rmcs_install") / relative[len(prefix):]
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit("Remote binary hash differs; build and sync before capture: " + str(path))
    actual_binaries[str(path)] = actual
if not actual_binaries:
    raise SystemExit("No frozen binaries")
parameters = request["parameters"].encode()
if hashlib.sha256(parameters).hexdigest() != request["parameters_sha256"]:
    raise SystemExit("Parameter hash mismatch")
run.mkdir(parents=True)
(run / "parameters.yaml").write_bytes(parameters)
(run / "manifest.json").write_text(json.dumps(request["manifest"], indent=2) + "\n")
environment_files = [Path("/root/env_setup.bash"), Path("/root/env_setup.zsh")]
previous_environment = {str(path): path.read_bytes() for path in environment_files}
receipt = {
    "started_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
    "hostname": platform.node(), "architecture": platform.machine(),
    "kernel": platform.release(), "binary_sha256": actual_binaries,
    "fixture": request["fixture"], "pid": None, "outcome": "not_started",
    "timing_scope": request["scope"],
}
for path in environment_files:
    (run / (path.name + ".before")).write_bytes(previous_environment[str(path)])
process = None
selected_environment = {}
def stop_signal(signum, frame):
    raise KeyboardInterrupt("Capture supervisor received signal " + str(signum))
for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(signum, stop_signal)

def last_row(path):
    if not path.is_file():
        return None
    with path.open("rb") as stream:
        header = stream.readline().decode()
        size = stream.seek(0, 2)
        offset = max(0, size - 65536)
        stream.seek(offset)
        lines = stream.read().split(b"\n")[:-1]
        lines = lines[1:]
        if not lines:
            return None
        names = next(csv.reader([header]))
        values = next(csv.reader([lines[-1].decode()]))
        return dict(zip(names, values)) if len(names) == len(values) else None

try:
    for path in environment_files:
        previous = previous_environment[str(path)]
        selected, count = re.subn(rb'export RMCS_ROBOT_TYPE="[^\n"]*"', b'export RMCS_ROBOT_TYPE="wheel-leg-latency"', previous)
        if count != 1:
            raise ValueError("Cannot select a safe default in " + str(path))
        selected_environment[str(path)] = selected
    subprocess.run([str(set_robot), "wheel-leg-latency"], check=True)
    if any(path.read_bytes() != selected_environment[str(path)] for path in environment_files):
        raise ValueError("Unexpected set-robot result")
    parameters_path = str(run / "parameters.yaml")
    import shlex
    command = "source /opt/ros/jazzy/setup.bash && source /rmcs_install/local_setup.bash && exec ros2 run rmcs_executor rmcs_executor --ros-args --params-file " + shlex.quote(parameters_path)
    with (run / "console.log").open("x") as console:
        process = subprocess.Popen(["bash", "-lc", command], stdout=console, stderr=subprocess.STDOUT, start_new_session=True)
        receipt.update(pid=process.pid, process_group=process.pid, command=command, outcome="running")
        (run / "runtime.json").write_text(json.dumps(receipt, indent=2) + "\n")
        expires = time.monotonic() + request["timeout"] + (0. if request.get("deployment_shadow") else 5.)
        last_shadow_pd = 0
        last_shadow_action = 0
        previous_state = None
        while process.poll() is None and time.monotonic() < expires:
            row = last_row(run / "control.csv")
            if row:
                prefix = "/wheel_leg/latency/"
                state = {name: row.get(prefix + name, "") for name in ("stage", "active", "completed", "fault")}
                if state != previous_state:
                    print(json.dumps(state), flush=True)
                    previous_state = state
                fault = state["fault"]
                if request.get("deployment_shadow"):
                    last_shadow_pd = int(row.get("/wheel_leg/rl/latency/pd_sequence", "0"))
                    last_shadow_action = int(row.get("/wheel_leg/rl/latency/first_pd_action_seq", "0"))
                    fault = row.get("/wheel_leg/rl/fault_latched", "0")
                    if fault.lower() in ("false", "0"):
                        fault = "0"
                    if (row.get("/wheel_leg/enable_request", "0").lower() not in ("false", "0")
                            or row.get("/wheel_leg/rl/latency/shadow", "0").lower() not in ("true", "1")):
                        fault = "shadow_output_gate"
                if fault not in ("", "0"):
                    receipt.update(outcome="fault", fault=fault)
                    break
                if state["completed"].lower() in ("1", "true"):
                    receipt["outcome"] = "completed"
                    time.sleep(.3)
                    break
            time.sleep(.1)
        if receipt["outcome"] == "running":
            if process.poll() is not None:
                receipt["outcome"] = "process_exit"
            elif request.get("deployment_shadow"):
                receipt.update(shadow_last_pd=last_shadow_pd, shadow_last_action=last_shadow_action)
                receipt["outcome"] = "completed" if last_shadow_pd >= 500 and last_shadow_action >= 500 else "insufficient_shadow_actions"
            else:
                receipt["outcome"] = "supervisor_timeout"
except BaseException as error:
    receipt.update(outcome="supervisor_error", error=str(error))
finally:
    if process is not None:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            if process.poll() is not None:
                break
            try:
                os.killpg(process.pid, signum)
            except ProcessLookupError:
                break
            try:
                process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                pass
        receipt["exit_code"] = process.wait()
    receipt["environment_restored"] = True
    for path in environment_files:
        selected = selected_environment.get(str(path))
        if selected is not None and path.read_bytes() == selected:
            path.write_bytes(previous_environment[str(path)])
        elif selected is not None and path.read_bytes() != previous_environment[str(path)]:
            receipt["environment_restored"] = False
    receipt["finished_utc"] = datetime.datetime.now(datetime.timezone.utc).isoformat()
    (run / "runtime.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(json.dumps(receipt), flush=True)
raise SystemExit(0 if receipt["outcome"] == "completed" else 2)
'''


def ssh_command(remote, command):
    return ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
            "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=3", remote, command]


def fetch(remote, runtime, output):
    for name in ("events.csv", "control.csv", "console.log", "runtime.json"):
        target = output / name
        temporary = output / (name + ".part")
        with temporary.open("wb") as stream:
            result = subprocess.run(ssh_command(remote, shlex.join(["cat", str(runtime / name)])),
                                    stdout=stream, timeout=45.)
        if result.returncode:
            print("Could not retrieve " + name + "; remote original retained", file=sys.stderr)
        else:
            temporary.replace(target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--remote", default="remote")
    parser.add_argument("--fixture", choices=("body_and_legs_fixed_wheels_airborne", "body_supported_wheels_airborne"))
    parser.add_argument("--fetch-only", action="store_true")
    args = parser.parse_args()
    output = args.capture.resolve()
    manifest = json.loads((output / "manifest.json").read_text())
    runtime = Path(manifest["runtime_output"])
    if not runtime.is_absolute() or runtime == Path("/"):
        parser.error("Capture manifest requires a dedicated absolute runtime directory")
    if args.fetch_only:
        fetch(args.remote, runtime, output)
        return 0
    if not args.fixture:
        parser.error("Record the actual supported fixture with --fixture before enabling motors")
    shadow = manifest.get("deployment_shadow") and manifest.get("scope") == "deployment_shadow"
    if not shadow and (not manifest.get("software_start") or manifest.get("scope") != "host_command_to_reported_current"):
        parser.error("Only a dedicated frozen software-start probe can be launched")
    if not shadow and manifest["axis"] not in ("left_wheel", "right_wheel") and args.fixture != "body_and_legs_fixed_wheels_airborne":
        parser.error("Leg current-response capture requires the body and legs to be restrained")
    parameters = (output / "parameters.yaml").read_text()
    if hashlib.sha256(parameters.encode()).hexdigest() != manifest["parameters_sha256"]:
        parser.error("Frozen parameters changed; prepare a new capture")
    if not manifest["binary_sha256"]:
        parser.error("Build first; capture has no binary hashes")
    root = Path(__file__).resolve().parents[2]
    for relative, expected in manifest["source_sha256"].items():
        path = Path(relative)
        if not path.is_absolute():
            path = root / path
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            parser.error("Source changed since capture preparation: " + str(path))
    request = {key: manifest[key] for key in ("runtime_output", "binary_sha256", "parameters_sha256", "deployment_shadow", "scope")}
    request.update(manifest=manifest, parameters=parameters, fixture=args.fixture)
    import yaml
    request["timeout"] = 30. if shadow else yaml.safe_load(parameters)["latency_probe"]["ros__parameters"]["software_timeout_s"]
    command = shlex.join(["python3", "-c", REMOTE_CAPTURE])
    result = subprocess.run(ssh_command(args.remote, command), input=json.dumps(request), text=True, timeout=request["timeout"] + 40.)
    fetch(args.remote, runtime, output)
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
