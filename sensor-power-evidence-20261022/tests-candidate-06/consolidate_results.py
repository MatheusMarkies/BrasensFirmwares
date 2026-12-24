"""Collect simulation results and compiler memory evidence for candidate-06."""
from pathlib import Path
import json
import hashlib
from elftools.elf.elffile import ELFFile

HERE = Path(__file__).resolve().parent
BUILD = HERE.parent / "candidate-06"
manifest = json.loads((BUILD / "sensor-v2-1111B-lowpower-full-build.json").read_text())
assert hashlib.sha256(Path(manifest["elf"]).read_bytes()).hexdigest() == manifest["elf_sha256"]
for path, digest in manifest["source_sha256"].items():
    assert hashlib.sha256(Path(path).read_bytes()).hexdigest() == digest, path
suites = {}
for filename, count in [("power-results.json", 24), ("receipts-results.json", 17),
                        ("arm-test-results.json", 10), ("capture-v2-test-results.json", 8),
                        ("network-test-results.json", 9), ("network_runtime-test-results.json", 15),
                        ("power-transitions-elf-results.json", 10)]:
    result = json.loads((HERE / filename).read_text())
    assert result["groups_passed"] == count and not result.get("failure_line", 0)
    assert result.get("finished", 1) == 1
    suites[filename] = {"groups_passed": count, "file_sha256": hashlib.sha256((HERE / filename).read_bytes()).hexdigest()}
measurements = json.loads((HERE / "sensor-measurements-elf-results.json").read_text())
assert measurements["soc_percent"] == 75.25 and measurements["negative_temperature_c"] == -5
with Path(manifest["elf"]).open("rb") as handle:
    executable = ELFFile(handle)
    linked = {symbol.name for symbol in executable.get_section_by_name(".symtab").iter_symbols()
              if isinstance(symbol["st_shndx"], int)}
frames = []
for path in BUILD.rglob("*.su"):
    for line in path.read_text().splitlines():
        fields = line.split("\t")
        if len(fields) >= 3:
            function = fields[0].rsplit(":", 1)[-1]
            if function in linked:
                frames.append({"function": function, "bytes": int(fields[1]), "kind": fields[2]})
frames.sort(key=lambda frame: frame["bytes"], reverse=True)
result = {"candidate": manifest["elf"], "candidate_sha256": manifest["elf_sha256"],
          "candidate_source_hashes_verified": True, "groups_passed": sum(suite["groups_passed"] for suite in suites.values()),
          "suites": suites, "sensor_measurements": measurements,
          "memory": {key: manifest[key] for key in ["flash_bytes", "static_ram_bytes", "reserved_heap_bytes", "reserved_stack_bytes", "ram_free_above_linker_reservations"]},
          "largest_linked_compiler_frames": frames[:12],
          "legacy_4152_byte_fifo_function_linked": "KX122_ReadFIFOData" in linked,
          "stack_scope": "individual compiler frames; no dynamic maximum or full call-chain watermark",
          "simulation_scope": "Unicorn ARM Cortex-M0+ code; simulated RTC, radio, I2C, SPI and interrupts; no current or physical timing proof",
          "instrumented_main_lora": "-fno-inline -fno-ipa-cp -fno-ipa-sra, other 35 objects from exact candidate-06",
          "hardware_access": False, "flashed_by_tests": False}
(HERE / "summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
print(json.dumps({key: value for key, value in result.items() if key not in ("suites", "sensor_measurements")}, indent=2))
