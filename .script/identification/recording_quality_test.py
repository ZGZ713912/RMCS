#!/usr/bin/env python3
"""Offline recording integrity and provenance checks."""

import csv
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import audit_recording_quality as quality


def write_csv(path, columns, rows):
    with path.open("w", newline="") as target:
        writer = csv.writer(target)
        writer.writerow(columns)
        writer.writerows(rows)
    return path


class RecordingQualityTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)

    def test_exact_clock_and_repeated_snapshot(self):
        base = 2**55 + 3
        columns = ["/wheel_leg/sweep/control_steady_ns", "/predefined/update_count",
                   "/axis/feedback_steady_ns", "/axis/feedback_sequence"]
        path = write_csv(self.directory / "raw.csv", columns, [
            (base, 0, 0, 0),
            (base + 1, 1, base, 10),
            (base + 2, 2, base, 10),
            (base + 3, 4, base + 2, 12),
        ])
        result = quality.audit_csv(path)
        assert result["issues"] == []
        assert result["row_clock"]["positive_interval_ns"]["p50"] == 1
        assert result["update_counter"]["unobserved_updates"] == 1
        frame = result["frame_clocks"][columns[2]]
        assert frame["unavailable_rows"] == 1
        assert frame["repeated_timestamps"] == 1
        assert frame["unobserved_sequence_numbers"] == 1
        assert frame["positive_interval_ns"]["max"] == 2


    def test_bad_rows_and_nonmonotonic_sequence(self):
        path = write_csv(self.directory / "raw.csv", ["/axis/feedback_steady_ns", "/axis/feedback_sequence"],
                         [(20, 5), (30, 4), (40,), ("NaN", 6)])
        report = quality.audit_csv(path)
        assert report["malformed_rows"] == 1
        assert report["first_malformed_line"] == report["last_malformed_line"] == 4
        assert set(report["issues"]) == {"row_width_mismatch", "inconsistent_observed_frame_clock"}
        frame = report["frame_clocks"]["/axis/feedback_steady_ns"]
        assert frame["sequence_regressions"] == 1
        assert frame["invalid_rows"] == 1


    def test_legacy_seconds_uses_nearest_nanosecond(self):
        path = write_csv(self.directory / "legacy.csv", ["/predefined/timestamp"],
                         [("1524.1992703389999",), ("1524.2042703390001",)])
        report = quality.audit_csv(path)
        assert report["issues"] == []
        assert report["row_clock"]["positive_interval_ns"]["max"] == 5_000_000


    def test_trace_footer_and_independent_streams(self):
        header = ["event", "axis", "sequence", "steady_ns", "end_steady_ns", "value", "code"]
        trace = [(1, 0, 6, 100, 0, 0, 1), (2, 0, 1, 90, 0, 0, 1),
                 (1, 0, 7, 101, 0, 0, 1), (2, 0, 2, 91, 0, 0, 1)]
        path = write_csv(self.directory / "events.csv", header, trace + [(9, -1, 0, 110, 0, 0, 0)])
        report = quality.audit_csv(path)
        assert report["clean_footer"]
        assert report["issues"] == []
        assert set(report["event_streams"]) == {"event_1/axis_0", "event_2/axis_0"}
        write_csv(path, header, trace + [(9, -1, 3, 110, 0, 0, 0)])
        report = quality.audit_csv(path)
        assert not report["clean_footer"]
        assert report["reported_dropped_events"] == 3


    def test_manifest_checksums_and_duplicate_partition(self):
        directory = self.directory / "acquisition"
        directory.mkdir()
        raw = write_csv(directory / "raw.csv", ["/predefined/timestamp"], [("123.000000001",), ("123.000000003",)])
        params = directory / "parameters.yaml"
        params.write_text("test: true\n")
        sources = directory / "source"
        sources.mkdir()
        source = sources / "input.txt"
        source.write_text("test\n")
        manifest = {"raw_csv": raw.name, "parameters": params.name,
                    "parameters_sha256": hashlib.sha256(params.read_bytes()).hexdigest(),
                    "source_sha256": {source.name: hashlib.sha256(source.read_bytes()).hexdigest()},
                    "rig": {"split": "fit"}}
        (directory / "manifest.json").write_text(json.dumps(manifest))
        good = quality.audit([(directory, "fit")])
        assert good["structural_checks_passed"]
        assert good["acquisitions"][0]["files"][0]["row_clock"]["positive_interval_ns"]["p50"] == 2
        duplicate = quality.audit([(directory, "fit"), (raw, "validation")])
        assert not duplicate["structural_checks_passed"]
        assert len(duplicate["duplicate_files"]) == 1
        params.write_text("test: false\n")
        source.unlink()
        bad = quality.audit([(directory, "validation")])
        assert not bad["structural_checks_passed"]
        assert bad["acquisitions"][0]["issues"] == ["declared_split_mismatch", "parameters_checksum_mismatch",
                                                    "source_checksum_mismatch: input.txt"]


if __name__ == "__main__":
    unittest.main()
