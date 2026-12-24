"""Compile and execute the exact shared v2 wire codec as ARM instructions, without hardware writes."""
from pathlib import Path
import hashlib
import json
import struct
import subprocess
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR

HERE = Path(__file__).resolve().parent
ROOT = Path(r"D:\BrasensFirmwares")
BIN = Path(r"C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin")
sensor = ROOT / "VibSensor 3.0 HAL/Core/Inc/CaptureProtocolV2.h"
gateway = ROOT / "Mainboard MonoChip/Core/Inc/CaptureProtocolV2.h"
assert sensor.read_bytes() == gateway.read_bytes(), "Codec copies differ"
link = HERE / "tests/test_capture_v2.ld"
link.write_text("ENTRY(run_tests)\nSECTIONS { . = 0x08000000; .text : { *(.text*) *(.rodata*) } .ARM.exidx : { *(.ARM.exidx*) } . = 0x20000000; .data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } _end = .; end = .; }\n")
elf = HERE / "tests/test_capture_v2.elf"
cmd = [str(BIN / "arm-none-eabi-gcc.exe"), "-std=gnu11", "-mcpu=cortex-m0plus", "-mthumb", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
       "-ffunction-sections", "-fdata-sections", "-I" + str(sensor.parent), str(HERE / "tests/test_capture_v2.c"),
       "-nostartfiles", "--specs=nano.specs", "--specs=nosys.specs", "-T" + str(link), "-Wl,--gc-sections", "-o", str(elf), "-lm"]
build = subprocess.run(cmd, capture_output=True, text=True)
(HERE / "capture-v2-tests-build.log").write_text(build.stdout + build.stderr, encoding="utf-8")
if build.returncode:
    print(build.stderr[-3000:])
    raise SystemExit(build.returncode)
cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
cpu.mem_map(0x08000000, 0x10000)
cpu.mem_map(0x20000000, 0x10000)
with elf.open("rb") as handle:
    executable = ELFFile(handle)
    for segment in executable.iter_segments():
        if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
            cpu.mem_write(segment["p_vaddr"], segment.data())
    symbols = {s.name: s["st_value"] for s in executable.get_section_by_name(".symtab").iter_symbols()}
cpu.reg_write(UC_ARM_REG_SP, 0x2000F000)
cpu.reg_write(UC_ARM_REG_LR, 0x0800F001)
cpu.emu_start(symbols["run_tests"] | 1, 0x0800F000, timeout=60000000, count=10000000)
read = lambda name: struct.unpack("<I", cpu.mem_read(symbols[name], 4))[0]
result = {"groups_passed": read("test_count"), "failure_line": read("failure_line"), "finished": read("finished"),
          "execution": "ARM Cortex-M0+ wire codec and sensor conversions under Unicorn; no radio/FRAM/modem integration or flashing",
          "codec_sha256": hashlib.sha256(sensor.read_bytes()).hexdigest(), "max_radio_frame": 250}
(HERE / "capture-v2-test-results.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
print(json.dumps(result))
if result["failure_line"] or not result["finished"] or result["groups_passed"] != 8:
    raise SystemExit(1)
