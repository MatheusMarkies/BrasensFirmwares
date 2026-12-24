"""Expose static reviewed sensor readers and LoRa functions for ARM fixtures.

Uses the frozen candidate reviewed main.c plus the other freshly built candidate reviewed objects.
The resulting ELF is an emulation fixture and must not be flashed.
"""
from pathlib import Path
import subprocess
import json
import hashlib

HERE = Path(__file__).resolve().parent
BASE = Path(r"D:\BrasensFirmwares\VibSensor 3.0 HAL")
BUILD = HERE.parent / "candidate-06"
ROOT = Path(r"D:\BrasensFirmwares\VibSensor 3.0 HAL")
BIN = Path(r"C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin")
fixture = HERE / "measurement-fixture"
fixture.mkdir(exist_ok=True)
sources = [BASE / "Core/Src/main.c", BASE / "Core/Src/LORA.c"]
rebuilt_objects = [fixture / (source.stem + ".o") for source in sources]
manifest = json.loads((BUILD / "sensor-v2-1111B-lowpower-full-build.json").read_text())
for source in sources:
    assert hashlib.sha256(source.read_bytes()).hexdigest() == manifest["source_sha256"][str(source)]
elf = fixture / "sensor-measurement-fixture.elf"
messages = []

def run(command):
    result = subprocess.run(command, capture_output=True, text=True)
    messages.append(result.stdout + result.stderr)
    (fixture / "build.log").write_text("\n".join(messages), encoding="utf-8")
    if result.returncode:
        raise RuntimeError(result.stderr[-3500:])

includes = [BASE / "Core/Inc", *[ROOT / path for path in (
    "Drivers/STM32L0xx_HAL_Driver/Inc", "Drivers/STM32L0xx_HAL_Driver/Inc/Legacy",
    "Drivers/CMSIS/Device/ST/STM32L0xx/Include", "Drivers/CMSIS/Include")]]
compile_flags = [
     "-mcpu=cortex-m0plus", "-mthumb", "-mfloat-abi=soft", "-std=gnu11", "-g3", "-Os",
     "-fno-inline", "-fno-ipa-cp", "-fno-ipa-sra", "-ffunction-sections", "-fdata-sections",
     "-fstack-usage", "--specs=nano.specs", "-DDEBUG", "-DUSE_HAL_DRIVER", "-DSTM32L053xx",
     "-DBRASENS_NETWORK_ENABLED=1", '-DBRASENS_SENSOR_KEY="1111B"', "-DBRASENS_SENSOR_DEBUG=1",
     "-DBRASENS_SENSOR_LOWPOWER=1", "-DBRASENS_CAPTURE_PROTOCOL_V2=1", *["-I" + str(path) for path in includes]]
for source, obj in zip(sources, rebuilt_objects):
    run([str(BIN / "arm-none-eabi-gcc.exe"), str(source), "-c", "-o", str(obj), *compile_flags])
objects = [path for path in BUILD.rglob("*.o") if path.relative_to(BUILD).as_posix() not in ("Core/Src/main.o", "Core/Src/LORA.o")]
run([str(BIN / "arm-none-eabi-gcc.exe"), "-o", str(elf), *map(str, rebuilt_objects), *map(str, objects),
     "-mcpu=cortex-m0plus", "-mthumb", "-mfloat-abi=soft", "-T" + str(ROOT / "STM32L053C8TX_FLASH.ld"),
     "--specs=nosys.specs", "--specs=nano.specs", "-Wl,-Map=" + str(elf.with_suffix(".map")),
     "-Wl,--gc-sections", "-static", "-u", "_printf_float", "-Wl,--start-group", "-lc", "-lm", "-Wl,--end-group"])
result = {"elf": str(elf), "source_sha256": {str(source): hashlib.sha256(source.read_bytes()).hexdigest() for source in sources},
          "elf_sha256": hashlib.sha256(elf.read_bytes()).hexdigest(), "baseline_other_objects": len(objects),
          "main_flags_added": "-fno-inline -fno-ipa-cp -fno-ipa-sra", "purpose": "emulation fixture only", "flashed": False}
(fixture / "provenance.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
print(json.dumps(result, indent=2))
