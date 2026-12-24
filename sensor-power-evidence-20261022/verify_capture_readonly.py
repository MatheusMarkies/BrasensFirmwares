"""Read-only DB verification of the real 1111B session-1 capture.

Uses the existing local backend configuration loader without displaying secrets.
Does not generate packets, write SQL data, access UART, or access ST-Link.
"""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import re
import struct
import zlib

BASE = Path(r"D:\BrasensFirmwares\sensor-power-evidence-20261022")
LOADER = Path(r"C:\Users\Matheus Markies\Documents\ChatGPT\Analise de Vibração\firmware-verification\sensor-power-20261022\check_backend_readonly.py")
UID = "1047383132343238002f004d"
SESSION = "00000001"
SEQUENCE = 1
parser = argparse.ArgumentParser()
parser.add_argument("--output", type=Path)
parser.add_argument("--bridge-log", type=Path, action="append")
parser.add_argument("--session", default=SESSION)
parser.add_argument("--sequence", type=int, default=SEQUENCE)
args = parser.parse_args()
SESSION = args.session.upper()
SEQUENCE = args.sequence
assert re.fullmatch(r"[0-9A-F]{8}", SESSION) and 0 < SEQUENCE <= 0xFFFFFFFF
now = datetime.datetime.now(datetime.timezone.utc)
destination = args.output or BASE / ("backend-capture-" + now.strftime("%Y%m%dT%H%M%SZ") + ".json")
assert destination.resolve().is_relative_to(BASE.resolve())
loader_text = LOADER.read_text()
assert "connection.set_session(readonly=True)" in loader_text
setup = loader_text.split("cursor=connection.cursor()", 1)[0]
state = {}
exec(compile(setup, str(LOADER), "exec"), state)
connection = state["connection"]
connection.set_session(readonly=True, isolation_level="REPEATABLE READ")
cursor = connection.cursor()
cursor.execute("show transaction_read_only")
assert cursor.fetchone()[0] == "on"
result = {"observed_at_utc": now.isoformat(), "read_only": True, "sensor_uid": UID,
          "capture_session": SESSION, "capture_sequence": SEQUENCE,
          "loader_sha256": hashlib.sha256(loader_text.encode()).hexdigest(),
          "verification_script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
cursor.execute("show TimeZone")
result["database_timezone"] = cursor.fetchone()[0]
cursor.execute("select column_name,data_type from information_schema.columns where table_schema='public' and table_name='sensor_capture' order by ordinal_position")
result["sensor_capture_columns"] = dict(cursor.fetchall())
cursor.execute("select * from sensor_device where sensor_uid=%s", (UID,))
row = cursor.fetchone()
result["sensor_device"] = dict(zip([column.name for column in cursor.description], row)) if row else None
cursor.execute("select * from sensor_capture where sensor_uid=%s and capture_session=%s and capture_sequence=%s", (UID, SESSION, SEQUENCE))
row = cursor.fetchone()
capture = dict(zip([column.name for column in cursor.description], row)) if row else None

def bytes_value(value):
    if value is None:
        return b""
    if isinstance(value, int):
        cursor.execute("select lo_get(%s)", (value,))
        return bytes(cursor.fetchone()[0])
    return bytes(value)

payload = b""
if capture:
    payload = bytes_value(capture.pop("payload", None))
    presence = bytes_value(capture.pop("presence", None))
    total = int(capture["total_samples"])
    packets = (total + 37) // 38
    present = [index for index in range(packets) if index // 8 < len(presence) and presence[index // 8] & (1 << (index % 8))]
    missing = [index * 38 for index in range(packets) if index not in present]
    received_samples = sum(min(38, total - index * 38) for index in present)
    computed_crc = zlib.crc32(payload) & 0xFFFFFFFF
    computed_sha = hashlib.sha256(payload).hexdigest()
    capture.update({"payload_bytes": len(payload), "presence_hex": presence.hex(),
                    "expected_packets": packets, "received_packets": len(present),
                    "received_samples_per_axis": received_samples, "missing_packet_starts": missing,
                    "computed_raw_crc32": computed_crc, "computed_raw_sha256": computed_sha,
                    "stored_crc_matches_payload": capture.get("raw_crc32") == computed_crc,
                    "stored_sha_matches_payload": capture.get("raw_sha256") == computed_sha,
                    "complete_4096_xyz": total == 4096 and len(payload) == 4096 * 6 and not missing,
                    "summary_completed_in_db": capture.get("completed_at") is not None})
result["sensor_capture"] = capture
connection.rollback()
connection.close()

# Independently compare all real V samples available in the USB bridge log.
bridges = args.bridge_log or sorted(BASE.glob("server-on*/bridge.log"))
observed = {}
conflicts = []
summaries = []
receipts = []
http_statuses = {}
latest_v = None
if bridges:
    log_snapshots = [(path, path.read_bytes()) for path in bridges if path.exists()]
    raw_log = b"\n".join(snapshot for path, snapshot in log_snapshots)
    for line in raw_log.decode("utf-8", errors="replace").splitlines():
        if "[HTTP] status " in line:
            code = line.split("[HTTP] status ", 1)[1].split(",", 1)[0]
            http_statuses[code] = http_statuses.get(code, 0) + 1
        brace = line.find("{")
        if brace < 0:
            continue
        try:
            document = json.loads(line[brace:])
        except (json.JSONDecodeError, ValueError):
            continue
        if document.get("status") == "committed" and document.get("captureSession") == SESSION and document.get("captureSequence") == SEQUENCE:
            receipts.append({"log_time": line.split(" ", 1)[0], "receipt": document})
        if document.get("sensorUid") != UID or document.get("captureSession") != SESSION or document.get("captureSequence") != SEQUENCE:
            continue
        if document.get("type") == "D":
            summaries.append({"log_time": line.split(" ", 1)[0], "summary": document})
        elif document.get("type") == "V":
            start = int(document["start"])
            latest_v = {"log_time": line.split(" ", 1)[0], "start": start, "end": document.get("end")}
            for offset, values in enumerate(document["dataPackage"]):
                point = struct.pack("<hhh", int(values["x"]), int(values["y"]), int(values["z"]))
                index = start + offset
                if index in observed and observed[index] != point:
                    conflicts.append(index)
                observed[index] = point
    not_yet_present = [index for index in observed if capture and index // 38 not in present]
    mismatches = [index for index, point in observed.items() if index not in not_yet_present and payload[index * 6:index * 6 + 6] != point]
    result["bridge_log"] = {"files": [{"file": str(path), "bytes": len(snapshot), "sha256": hashlib.sha256(snapshot).hexdigest()} for path, snapshot in log_snapshots], "bytes_read": len(raw_log),
                            "snapshot_sha256": hashlib.sha256(raw_log).hexdigest(),
                            "observed_unique_xyz_samples": len(observed), "latest_v": latest_v,
                            "conflicting_duplicate_indices": sorted(set(conflicts)),
                            "samples_differing_from_db_payload": mismatches,
                            "samples_not_present_at_db_snapshot": not_yet_present,
                            "http_status_counts": http_statuses,
                            "d_summaries": summaries, "committed_receipts": receipts}
    if capture:
        total = int(capture["total_samples"])
        complete_observed = sorted(observed) == list(range(total))
        result["bridge_log"]["complete_xyz_observed"] = complete_observed
        if complete_observed:
            observed_payload = b"".join(observed[index] for index in range(total))
            result["bridge_log"]["raw_payload_digest"] = {"bytes": len(observed_payload),
                "crc32": zlib.crc32(observed_payload) & 0xFFFFFFFF,
                "sha256": hashlib.sha256(observed_payload).hexdigest(),
                "all_bytes_equal_db_payload": observed_payload == payload}
        result["bridge_log"]["summary_checks"] = []
        for entry in summaries:
            summary = entry["summary"]
            source = summary.get("batterySource", "unknown")
            numeric = struct.pack(">IIdddQ", int(summary["total_samples"]), int(summary["sample_rate"]),
                                  float(summary["sensitivity"]), float(summary.get("temperature", float("nan"))),
                                  float(summary["battery"]) if source == "max17048" else float("nan"), int(summary["rawCrc32"]))
            digest = hashlib.sha256(numeric + source.encode("utf-8")).hexdigest()
            result["bridge_log"]["summary_checks"].append({"log_time": entry["log_time"],
                "computed_summary_sha256": digest, "stored_summary_sha_matches": digest == capture.get("summary_sha256"),
                "raw_crc_matches_db_payload": summary["rawCrc32"] == capture["computed_raw_crc32"]})
        result["bridge_log"]["committed_receipt_checks"] = [{"log_time": entry["log_time"],
            "matches_db_capture_id": entry["receipt"].get("captureId") == str(capture["id"]),
            "matches_db_payload_crc": entry["receipt"].get("rawCrc32") == capture["computed_raw_crc32"]} for entry in receipts]

sensor_confirmations = []
idle_reports = []
for path in sorted(BASE.glob("server-on*/sensor.log")):
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "Server confirmation persisted" in line:
            sensor_confirmations.append({"file": str(path), "line": line})
        match = re.search(r"Power idle: stop=(\d+) sleep=(\d+) uptime=(\d+) last_ms=(\d+) error=(\d+)", line)
        if match:
            idle_reports.append({"log_time": line.split(" ", 1)[0], **dict(zip(["stop", "sleep", "uptime", "last_ms", "error"], map(int, match.groups())))})
result["sensor_log"] = {"confirmation_lines": sensor_confirmations, "idle_report_count": len(idle_reports),
                        "first_idle": idle_reports[0] if idle_reports else None, "last_idle": idle_reports[-1] if idle_reports else None,
                        "nonzero_errors": [entry for entry in idle_reports if entry["error"]]}
correlated = []
for receipt in receipts:
    receipt_time = datetime.datetime.fromisoformat(receipt["log_time"])
    for confirmation in sensor_confirmations:
        confirmation_time = datetime.datetime.fromisoformat(confirmation["line"].split(" ", 1)[0])
        delta = (confirmation_time - receipt_time).total_seconds()
        if 0 <= delta <= 30:
            correlated.append({**confirmation, "receipt_log_time": receipt["log_time"], "delay_after_receipt_ms": round(delta * 1000, 3),
                               "capture_id": receipt["receipt"].get("captureId")})
result["sensor_log"]["capture_confirmation_candidates"] = correlated
if correlated:
    latest_confirmation = max(datetime.datetime.fromisoformat(entry["line"].split(" ", 1)[0]) for entry in correlated)
    after = [entry for entry in idle_reports if datetime.datetime.fromisoformat(entry["log_time"]) >= latest_confirmation]
    result["sensor_log"]["idle_after_capture_confirmation"] = {"count": len(after), "first": after[0] if after else None,
                                                                "last": after[-1] if after else None,
                                                                "nonzero_errors": [entry for entry in after if entry["error"]]}
result["sensor_confirmation_scope"] = "Sensor log reports successful durable confirmation followed by repeated STOP/error=0 when present. This verifier does not independently read the sensor FRAM. A confirmation line alone can also denote provisioning; correlate it with the matching D/committed receipt."
destination.write_text(json.dumps(result, indent=2, default=str), encoding="utf-8")
print(json.dumps({"report": str(destination), "read_only": True,
                  "device": result["sensor_device"], "capture": capture,
                  "bridge": result.get("bridge_log"), "sensor_log": result["sensor_log"]}, indent=2, default=str))
