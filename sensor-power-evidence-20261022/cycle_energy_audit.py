"""Offline audit only. Never opens COM ports or programs hardware.

Integrates unmodified INA226 samples on ESP device time, clipping each segment
to host-UTC event boundaries. Reports missing coverage instead of filling gaps.
Repeated captures must be observed start-to-start before a cycle is complete.
"""
from pathlib import Path
import csv
import datetime as dt
import hashlib
import json
import math
import re
import statistics

ROOT = Path(__file__).resolve().parent
SOURCES = [ROOT / name for name in ("server-on", "server-on-complete")]
PHASES_FILE = ROOT / "firmware-phases.json"
MAX_DEVICE_SEGMENT_MS = 15.0  # 100 Hz source: allow jitter, not missing 20-100 ms spans.


def timestamp(text):
    return dt.datetime.fromisoformat(text)


def phase_at(when, phases):
    chosen = phases[0]
    for phase in phases:
        if phase.get("from_utc") is None or when >= timestamp(phase["from_utc"]):
            chosen = phase
    return chosen["label"]


def annotate_boots(events, frames, phases):
    boot = 0
    ordinal = 0
    current_start = None
    start_count = 0
    timeline = [(timestamp(row["utc"]), "event", row) for row in events]
    timeline += [(timestamp(row["utc"]), "frame", row) for row in frames]
    for when, kind, row in sorted(timeline, key=lambda item: (item[0], item[1])):
        if kind == "event" and row["kind"] == "boot":
            boot += 1
            ordinal = 0
            current_start = None
        if kind == "event" and row["kind"] == "capture_start":
            ordinal += 1
            start_count += 1
            current_start = row["utc"]
            row["global_start_marker_ordinal"] = start_count
        row["boot_id"] = boot
        row["firmware_phase"] = phase_at(when, phases)
        row["capture_marker_ordinal_this_boot"] = ordinal or None
        row["capture_start_utc"] = current_start


def frame_coverage(members):
    vibrations = [row for row in members if row["type"] == "V"]
    intervals = sorted(set((row["start"], row["end"]) for row in vibrations if
                           isinstance(row["start"], int) and isinstance(row["end"], int)))
    missing = []
    covered_to = 0
    overlap = 0
    for start, end in intervals:
        if start > covered_to:
            missing.append([covered_to, start])
        if start < covered_to:
            overlap += min(covered_to, end) - start
        covered_to = max(covered_to, end)
    if covered_to < 4096:
        missing.append([covered_to, 4096])
    return {"observed_V_frames": len(vibrations), "unique_V_ranges": len(intervals),
            "duplicate_V_ranges": len(vibrations) - len(intervals),
            "overlapping_unique_range_samples": overlap,
            "missing_ranges_from_0_to_4096": missing,
            "first_observed_start": min((row["start"] for row in vibrations), default=None),
            "last_observed_end": max((row["end"] for row in vibrations), default=None),
            "observed_D_frames": sum(row["type"] == "D" for row in members),
            "bridge_range_coverage_complete": bool(intervals and not missing and covered_to == 4096),
            "CRC_and_backend_publication_verified_by_this_helper": False}


def load(with_details=False):
    records, events, frames, hashes = [], [], [], {}
    sizes, utc_regressions = {}, []
    invalid = 0
    for folder in SOURCES:
        path = folder / "ina226.csv"
        if path.exists():
            raw = path.read_bytes()
            hashes[str(path)] = hashlib.sha256(raw).hexdigest()
            sizes[str(path)] = len(raw)
            previous_utc = None
            for line_number, row in enumerate(csv.DictReader(raw.decode("utf-8", errors="replace").splitlines()), 2):
                try:
                    values = tuple(float(row[key]) for key in
                                   ("device_ms", "bus_V", "current_uA", "power_uW"))
                    if not all(math.isfinite(value) for value in values):
                        raise ValueError("nonfinite sample")
                    when = timestamp(row["host_utc"])
                    if previous_utc is not None and when < previous_utc:
                        utc_regressions.append({"file": str(path), "line": line_number,
                            "previous_utc": previous_utc.isoformat(), "utc": when.isoformat()})
                    previous_utc = when
                    records.append((when, *values))
                except (ValueError, KeyError, TypeError):
                    invalid += 1
        for name in ("sensor.log", "bridge.log"):
            path = folder / name
            if not path.exists():
                continue
            raw = path.read_bytes()
            hashes[str(path)] = hashlib.sha256(raw).hexdigest()
            sizes[str(path)] = len(raw)
            for line in raw.decode("utf-8", errors="replace").splitlines():
                try:
                    when = timestamp(line.split(" ", 1)[0])
                except (ValueError, IndexError):
                    continue
                kind = None
                if "Setup..." in line:
                    kind = "boot"
                elif "INICIANDO CICLO" in line:
                    kind = "capture_start"
                elif "Server confirmation persisted" in line:
                    kind = "final_receipt"
                if kind:
                    events.append({"utc": when.isoformat(), "text": line.split(" ", 1)[1],
                                   "kind": kind, "file": str(path)})
                offset = line.find("{")
                if offset < 0:
                    continue
                try:
                    obj = json.loads(line[offset:])
                    if obj.get("protocolVersion") == 2 and obj.get("type") in ("S", "D", "V"):
                        frames.append({"utc": when.isoformat(), "type": obj.get("type"),
                                       "key": obj.get("key"), "session": obj.get("captureSession"),
                                       "sequence": obj.get("captureSequence"),
                                       "start": obj.get("start"), "end": obj.get("end"),
                                       "total_samples": obj.get("total_samples"), "file": str(path)})
                except (ValueError, AttributeError):
                    pass
    records.sort(key=lambda row: row[0])
    events.sort(key=lambda row: row["utc"])
    result = records, events, frames, hashes, invalid
    if with_details:
        return (*result, {"source_snapshot_bytes": sizes, "host_utc_regressions": utc_regressions})
    return result


def integration_segments(records, start, end):
    for left, right in zip(records, records[1:]):
        host_seconds = (right[0] - left[0]).total_seconds()
        device_ms = right[1] - left[1]
        if device_ms < -(2**31):
            device_ms += 2**32
        if host_seconds == 0 and left[0] in (start, end) and device_ms > 0:
            yield {"boundary_ambiguity_ms": device_ms}
        if right[0] <= start or left[0] >= end:
            continue
        if host_seconds < 0 or not 0 < device_ms <= MAX_DEVICE_SEGMENT_MS:
            yield {"gap": {"left_utc": left[0].isoformat(), "right_utc": right[0].isoformat(),
                           "device_ms": device_ms, "host_seconds": host_seconds}}
            continue
        if host_seconds == 0:
            # Several serial lines can receive the same host timestamp after
            # buffering. A positive device delta still represents real charge.
            alpha, beta = 0.0, 1.0
        else:
            alpha = max(0.0, (start - left[0]).total_seconds() / host_seconds)
            beta = min(1.0, (end - left[0]).total_seconds() / host_seconds)
        seconds = device_ms / 1000.0 * (beta - alpha)
        current0 = left[3] + alpha * (right[3] - left[3])
        current1 = left[3] + beta * (right[3] - left[3])
        power0 = left[4] + alpha * (right[4] - left[4])
        power1 = left[4] + beta * (right[4] - left[4])
        yield {"left_utc": max(start, left[0]), "right_utc": min(end, right[0]),
               "device_seconds": seconds, "charge_uC": 0.5 * (current0 + current1) * seconds,
               "energy_uJ": 0.5 * (power0 + power1) * seconds,
               "host_timestamp_collision": host_seconds == 0, "raw_device_delta_ms": device_ms}


def integrate(records, start, end):
    charge = energy = covered = boundary_ambiguity = 0.0
    gaps, deltas = [], []
    host_timestamp_collisions = 0
    for segment in integration_segments(records, start, end):
        if "boundary_ambiguity_ms" in segment:
            boundary_ambiguity += segment["boundary_ambiguity_ms"]
        elif "gap" in segment:
            gaps.append(segment["gap"])
        else:
            charge += segment["charge_uC"]
            energy += segment["energy_uJ"]
            covered += segment["device_seconds"]
            deltas.append(segment["raw_device_delta_ms"])
            host_timestamp_collisions += segment["host_timestamp_collision"]
    included = [row for row in records if start <= row[0] <= end]
    requested = (end - start).total_seconds()
    tolerance = max(0.1, requested * 0.001)  # Explicit gross-coverage guard, not clock accuracy certification.
    return {"from_utc": start.isoformat(), "to_utc": end.isoformat(),
            "requested_host_seconds": requested,
            "covered_device_seconds": covered, "charge_uC": charge,
            "charge_uAh": charge / 3600.0, "energy_uJ": energy,
            "weighted_mean_uA": charge / covered if covered else None,
            "weighted_mean_uW": energy / covered if covered else None,
            "samples_inside": len(included), "gaps": gaps,
            "host_timestamp_collisions_with_valid_device_time": host_timestamp_collisions,
            "boundary_timestamp_ambiguity_ms": boundary_ambiguity,
            "device_vs_host_duration_difference_s": covered - requested,
            "duration_consistency_tolerance_s": tolerance,
            "device_host_duration_consistent": abs(covered - requested) <= tolerance,
            "maximum_integrated_device_delta_ms": max(deltas) if deltas else None,
            "maximum_allowed_device_delta_ms": MAX_DEVICE_SEGMENT_MS,
            "negative_samples_inside": sum(row[3] < 0 for row in included),
            "mean_bus_V": statistics.mean(row[2] for row in included) if included else None,
            "median_uA": statistics.median(row[3] for row in included) if included else None,
            "raw_values_clipped_or_filtered": False}


def main():
    records, events, frames, hashes, invalid, details = load(with_details=True)
    phases = json.loads(PHASES_FILE.read_text(encoding="utf-8"))
    hashes[str(PHASES_FILE)] = hashlib.sha256(PHASES_FILE.read_bytes()).hexdigest()
    details["source_snapshot_bytes"][str(PHASES_FILE)] = len(PHASES_FILE.read_bytes())
    annotate_boots(events, frames, phases)
    starts = [row for row in events if row["kind"] == "capture_start"]
    receipts = [row for row in events if row["kind"] == "final_receipt"]
    cycles = []
    rejected = []
    for first, second in zip(starts, starts[1:]):
        start, end = timestamp(first["utc"]), timestamp(second["utc"])
        if first["boot_id"] != second["boot_id"] or first["firmware_phase"] != second["firmware_phase"]:
            rejected.append({"from_utc": first["utc"], "to_utc": second["utc"],
                "reason": "reboot_or_firmware_change_between_capture_markers",
                "from_boot": first["boot_id"], "to_boot": second["boot_id"]})
            continue
        receipts_inside = [row["utc"] for row in receipts if start < timestamp(row["utc"]) < end and
                           row["boot_id"] == first["boot_id"] and row["capture_start_utc"] == first["utc"]]
        result = integrate(records, start, end)
        result["firmware_phase"] = first["firmware_phase"]
        result["boot_id"] = first["boot_id"]
        result["from_capture_marker_ordinal_this_boot"] = first["capture_marker_ordinal_this_boot"]
        result["to_capture_marker_ordinal_this_boot"] = second["capture_marker_ordinal_this_boot"]
        result["final_receipts_inside"] = receipts_inside
        result["delivery_complete_observed"] = bool(receipts_inside)
        result["start_to_start_cycle_observed"] = True
        result["coverage_brackets_both_anchors"] = bool(records and records[0][0] <= start and records[-1][0] >= end)
        result["eligible_complete_cycle_energy"] = bool(receipts_inside and not result["gaps"] and
            result["coverage_brackets_both_anchors"] and result["device_host_duration_consistent"] and
            not result["boundary_timestamp_ambiguity_ms"] and not details["host_utc_regressions"])
        result["start_to_first_receipt_seconds"] = ((timestamp(receipts_inside[0]) - start).total_seconds()
                                                     if receipts_inside else None)
        matching_frames = [row for row in frames if row["capture_start_utc"] == first["utc"]]
        identities = set((row["key"], row["session"], row["sequence"]) for row in matching_frames)
        result["logical_capture_evidence"] = [
            {"key": identity[0], "session": identity[1], "sequence": identity[2],
             **frame_coverage([row for row in matching_frames if
                 (row["key"], row["session"], row["sequence"]) == identity])}
            for identity in sorted(identities)]
        cycles.append(result)
    snapshots = []
    if records:
        for receipt in receipts:
            when = timestamp(receipt["utc"])
            start = when + dt.timedelta(seconds=0.25)
            if start < records[-1][0]:
                following = [timestamp(event["utc"]) for event in events if
                    timestamp(event["utc"]) > when and event["kind"] in ("boot", "capture_start")]
                end = min([records[-1][0], *following])
                if start >= end:
                    continue
                row = integrate(records, start, end)
                row["classification"] = "post_receipt_rest_window_may_include_control_traffic_not_complete_cycle"
                row["firmware_phase"] = receipt["firmware_phase"]
                row["boot_id"] = receipt["boot_id"]
                row["truncated_at_next_boot_or_capture"] = end != records[-1][0]
                snapshots.append(row)
    result = {"recorded_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
              "execution": "read-only offline snapshots; files may still be recording",
              "source_sha256_at_read": hashes, "invalid_csv_records": invalid,
              **details,
              "firmware_phases": phases,
              "first_ina_utc": records[0][0].isoformat() if records else None,
              "last_ina_utc": records[-1][0].isoformat() if records else None,
              "ina_samples": len(records), "events": events,
              "logical_bridge_frame_count": len(frames),
              "frame_groups": [], "observed_complete_anchor_intervals": cycles,
              "rejected_capture_anchor_intervals": rejected,
              "post_receipt_observations": snapshots,
              "firmware_saving_vs_original_demonstrated_by_this_capture": False,
              "comparison_note": "Restored backend/bridge and reduced retries change workload. Original and optimized firmware need matched working-network start-to-start cycles for attributable whole-cycle savings."}
    groups = {}
    for row in frames:
        key = (row["firmware_phase"], row["boot_id"], row["key"], row["session"], row["sequence"])
        groups.setdefault(key, []).append(row)
    for key, members in groups.items():
        result["frame_groups"].append({"firmware_phase": key[0], "boot_id": key[1],
            "key": key[2], "session": key[3], "sequence": key[4],
            "capture_start_utc": members[0]["capture_start_utc"],
            "capture_marker_ordinal_this_boot": members[0]["capture_marker_ordinal_this_boot"],
            "first_observed_utc": min(row["utc"] for row in members),
            "last_observed_utc": max(row["utc"] for row in members),
            **frame_coverage(members)})
    output = ROOT / "cycle-energy-audit.json"
    output.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({key: result[key] for key in ("recorded_utc", "first_ina_utc", "last_ina_utc",
          "ina_samples", "events", "frame_groups", "observed_complete_anchor_intervals",
          "post_receipt_observations")}, indent=2))


if __name__ == "__main__":
    main()
