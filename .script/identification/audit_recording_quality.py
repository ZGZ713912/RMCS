#!/usr/bin/env python3
"""Audit CSV integrity, clock continuity, and acquisition provenance offline."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from dataclasses import dataclass, field
from decimal import Decimal, InvalidOperation, ROUND_HALF_EVEN
from pathlib import Path


CONTROL_CLOCKS = ("/wheel_leg/sweep/control_steady_ns", "/predefined/timestamp")
FRAME_COLUMNS = (("/feedback_steady_ns", "/feedback_sequence"),
                 ("/tx_queued_steady_ns", "/tx_sequence"))
EVENT_COLUMNS = {"event", "axis", "sequence", "steady_ns", "end_steady_ns", "value", "code"}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def integer(text):
    try:
        return int(text)
    except (TypeError, ValueError):
        return None


def seconds_to_ns(text):
    try:
        value = Decimal(text) * 1_000_000_000
        if value.is_finite():
            return int(value.to_integral_value(rounding=ROUND_HALF_EVEN))
    except (InvalidOperation, TypeError, ValueError):
        pass
    return None


@dataclass
class ClockSeries:
    samples: int = 0
    unavailable: int = 0
    invalid: int = 0
    repeated: int = 0
    backwards: int = 0
    sequence_regressions: int = 0
    unobserved_sequences: int = 0
    inconsistent_pairs: int = 0
    last_ns: int | None = None
    last_sequence: int | None = None
    intervals: list[int] = field(default_factory=list)

    def add(self, stamp, sequence=None, *, has_sequence=False):
        if stamp is None or stamp < 0 or has_sequence and (sequence is None or sequence < 0):
            self.invalid += 1
            return
        if stamp == 0:
            if has_sequence and sequence != 0:
                self.inconsistent_pairs += 1
            self.unavailable += 1
            return
        if has_sequence and sequence == 0:
            self.inconsistent_pairs += 1
            return
        if self.last_ns is not None:
            delta = stamp - self.last_ns
            if delta > 0:
                self.intervals.append(delta)
            elif delta == 0:
                self.repeated += 1
            else:
                self.backwards += 1
            if has_sequence:
                sequence_delta = sequence - self.last_sequence
                if sequence_delta < 0:
                    self.sequence_regressions += 1
                elif sequence_delta > 1:
                    self.unobserved_sequences += sequence_delta - 1
                if (delta == 0) != (sequence_delta == 0):
                    self.inconsistent_pairs += 1
        self.samples += 1
        self.last_ns, self.last_sequence = stamp, sequence

    def report(self):
        intervals = sorted(self.intervals)
        stats = None
        if intervals:
            stats = {"min": intervals[0], "p50": intervals[(len(intervals) - 1) // 2],
                     "p95": intervals[(len(intervals) - 1) * 95 // 100], "max": intervals[-1]}
        return {"observed_rows": self.samples, "unavailable_rows": self.unavailable,
                "invalid_rows": self.invalid, "repeated_timestamps": self.repeated,
                "backwards_timestamps": self.backwards, "sequence_regressions": self.sequence_regressions,
                "unobserved_sequence_numbers": self.unobserved_sequences,
                "inconsistent_timestamp_sequence_pairs": self.inconsistent_pairs,
                "positive_interval_ns": stats}


def frame_series(header):
    columns = []
    for stamp_suffix, seq_suffix in FRAME_COLUMNS:
        for name in header:
            if name.endswith(stamp_suffix):
                prefix = name[:-len(stamp_suffix)]
                seq_name = prefix + seq_suffix
                columns.append((name, header.index(name),
                                header.index(seq_name) if seq_name in header else None, ClockSeries()))
    return columns


def audit_samples(reader, header, issues):
    clock_name = next((name for name in CONTROL_CLOCKS if name in header), None)
    clock_index = header.index(clock_name) if clock_name else None
    control = ClockSeries()
    frames = frame_series(header)
    update_index = header.index("/predefined/update_count") if "/predefined/update_count" in header else None
    update_previous, skipped, repeated_updates, regressed, invalid_updates = None, 0, 0, 0, 0
    rows, malformed = 0, 0
    first_malformed_line, last_malformed_line = None, None
    for row in reader:
        rows += 1
        if len(row) != len(header):
            malformed += 1
            if first_malformed_line is None:
                first_malformed_line = reader.line_num
            last_malformed_line = reader.line_num
            continue
        if clock_index is not None:
            value = row[clock_index]
            control.add(seconds_to_ns(value) if clock_name == "/predefined/timestamp" else integer(value))
        if update_index is not None:
            tick = integer(row[update_index])
            if tick is None or tick < 0:
                invalid_updates += 1
            else:
                if update_previous is not None:
                    skipped += max(0, tick - update_previous - 1)
                    repeated_updates += int(tick == update_previous)
                    regressed += int(tick < update_previous)
                update_previous = tick
        for _, stamp_index, seq_index, stream in frames:
            sequence = integer(row[seq_index]) if seq_index is not None else None
            stream.add(integer(row[stamp_index]), sequence, has_sequence=seq_index is not None)
    if malformed:
        issues.append("row_width_mismatch")
    if control.invalid or control.backwards or invalid_updates or regressed:
        issues.append("invalid_or_nonmonotonic_row_clock")
    if any(stream.invalid or stream.backwards or stream.sequence_regressions or stream.inconsistent_pairs
           for _, _, _, stream in frames):
        issues.append("inconsistent_observed_frame_clock")
    return {"kind": "samples", "rows": rows, "malformed_rows": malformed,
            "first_malformed_line": first_malformed_line, "last_malformed_line": last_malformed_line,
            "row_clock": {"column": clock_name, **control.report()} if clock_name else None,
            "update_counter": {"unobserved_updates": skipped, "regressions": regressed,
                               "repeated_updates": repeated_updates,
                               "invalid_rows": invalid_updates} if update_index is not None else None,
            "frame_clocks": {name: {"sequence_available": seq_index is not None, **stream.report()}
                             for name, _, seq_index, stream in frames}}


def audit_events(reader, header, issues):
    indices = {name: header.index(name) for name in EVENT_COLUMNS}
    streams = {}
    rows, malformed, footer_count, footer_dropped, last_kind = 0, 0, 0, None, None
    for row in reader:
        rows += 1
        if len(row) != len(header):
            malformed += 1
            continue
        kind, axis, seq, stamp = (integer(row[indices[name]]) for name in
                                 ("event", "axis", "sequence", "steady_ns"))
        if None in (kind, axis, seq, stamp) or stamp <= 0 or seq < 0:
            malformed += 1
            continue
        last_kind = kind
        if kind == 9:
            footer_count += 1
            footer_dropped = seq
        elif kind in (1, 2):
            key = f"event_{kind}/axis_{axis}"
            streams.setdefault(key, ClockSeries()).add(stamp, seq, has_sequence=True)
    clean_footer = footer_count == 1 and last_kind == 9 and footer_dropped == 0 and malformed == 0
    if not clean_footer:
        issues.append("missing_clean_close_or_dropped_trace_rows")
    if any(stream.invalid or stream.backwards or stream.sequence_regressions or stream.inconsistent_pairs
           or stream.unobserved_sequences or stream.repeated or stream.unavailable for stream in streams.values()):
        issues.append("inconsistent_event_stream")
    return {"kind": "events", "rows": rows, "malformed_rows": malformed,
            "clean_footer": clean_footer, "reported_dropped_events": footer_dropped,
            "event_streams": {key: stream.report() for key, stream in streams.items()}}


def audit_csv(path):
    issues = []
    before = path.stat()
    checksum = sha256(path)
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.reader(source, strict=True)
        header = next(reader, [])
        if not header or not all(header) or len(header) != len(set(header)):
            raise ValueError(f"Missing or duplicate CSV header in {path}")
        report = (audit_events(reader, header, issues) if EVENT_COLUMNS <= set(header)
                  else audit_samples(reader, header, issues))
    after = path.stat()
    final_newline = False
    if after.st_size:
        with path.open("rb") as source:
            source.seek(-1, 2)
            final_newline = source.read() in (b"\n", b"\r")
    if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
        issues.append("file_changed_during_audit")
    if not report["rows"]:
        issues.append("no_data_rows")
    return {"path": str(path.resolve()), "sha256": checksum, "issues": issues,
            "final_newline": final_newline, **report}


def contained_file(root, name):
    if not isinstance(name, str):
        raise ValueError("Manifest file path must be a string")
    path = (root / name).resolve()
    if not path.is_relative_to(root.resolve()) or not path.is_file():
        raise ValueError(f"Manifest file missing or outside acquisition: {name}")
    return path


def audit_acquisition(path, split):
    result = {"path": str(path.resolve()), "split": split, "issues": [], "files": []}
    if path.is_file():
        result["files"].append(audit_csv(path))
        result["provenance"] = "standalone_csv"
        return result
    manifest_path = contained_file(path, "manifest.json")
    manifest = json.loads(manifest_path.read_text())
    if not isinstance(manifest, dict) or not isinstance(manifest.get("rig", {}), dict) or not isinstance(
            manifest.get("source_sha256", {}), dict):
        raise ValueError("Invalid acquisition manifest structure")
    result.update(provenance="manifest", manifest_sha256=sha256(manifest_path),
                  declared_split=manifest.get("rig", {}).get("split"))
    if split != "unspecified" and result["declared_split"] not in (None, split):
        result["issues"].append("declared_split_mismatch")
    raw = contained_file(path, manifest["raw_csv"])
    params = contained_file(path, manifest["parameters"])
    if sha256(params) != manifest.get("parameters_sha256"):
        result["issues"].append("parameters_checksum_mismatch")
    for name, checksum in manifest.get("source_sha256", {}).items():
        try:
            matches = sha256(contained_file(path / "source", name)) == checksum
        except ValueError:
            matches = False
        if not matches:
            result["issues"].append(f"source_checksum_mismatch: {name}")
    result["files"].append(audit_csv(raw))
    events = path / "events.csv"
    if events.is_file() and events.resolve() != raw:
        result["files"].append(audit_csv(contained_file(path, "events.csv")))
    return result


def audit(paths):
    acquisitions, seen = [], {}
    overlaps = []
    for path, split in paths:
        try:
            result = audit_acquisition(path, split)
        except (OSError, ValueError, KeyError, TypeError, csv.Error) as error:
            result = {"path": str(path), "split": split, "issues": [str(error)], "files": []}
        acquisitions.append(result)
        for data in result["files"]:
            previous = seen.get(data["sha256"])
            if previous is not None:
                overlaps.append({"sha256": data["sha256"], "first": previous,
                                 "duplicate": {"path": data["path"], "split": split}})
            else:
                seen[data["sha256"]] = {"path": data["path"], "split": split}
    clean = bool(acquisitions) and not overlaps and not any(
        result["issues"] or any(data["issues"] for data in result["files"]) for result in acquisitions)
    return {"schema": "recording-quality-v1", "structural_checks_passed": clean,
            "acquisitions": acquisitions, "duplicate_files": overlaps,
            "clock_note": "Integer nanosecond fields are parsed exactly. Textual seconds are rounded to the nearest nanosecond.",
            "sequence_note": "Snapshot gaps count unobserved sequence numbers; they do not prove transport loss."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", nargs="*", type=Path)
    parser.add_argument("--fit", nargs="+", type=Path, default=[])
    parser.add_argument("--validation", nargs="+", type=Path, default=[])
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    inputs = [(path, split) for paths, split in ((args.recordings, "unspecified"),
              (args.fit, "fit"), (args.validation, "validation")) for path in paths]
    if not inputs:
        parser.error("Provide at least one CSV or acquisition directory")
    if args.output.exists():
        parser.error("Output already exists")
    result = audit(inputs)
    with args.output.open("x", encoding="utf-8") as target:
        json.dump(result, target, ensure_ascii=False, indent=2)
        target.write("\n")
    return 0 if result["structural_checks_passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
