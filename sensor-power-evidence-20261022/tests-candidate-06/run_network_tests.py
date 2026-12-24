"""Execute production transport, association and FRAM queue code as Cortex-M0+ instructions.

I2C is simulated; this is not an RF pilot and does not flash connected boards.
The large memory map holds the fixture's two FRAM images, not production RAM.
"""
from pathlib import Path
import hashlib
import json
import struct
import subprocess
import argparse
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR

HERE=Path(__file__).resolve().parent
ROOT=Path(r"D:\BrasensFirmwares")
COMPILER=Path(r"C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin\arm-none-eabi-gcc.exe")
SENSOR=ROOT/"VibSensor 3.0 HAL/Core/Inc"
GATEWAY=ROOT/"Mainboard MonoChip/Core/Inc"
parser=argparse.ArgumentParser()
parser.add_argument("--runtime",action="store_true")
args=parser.parse_args()
suite="network_runtime" if args.runtime else "network"
assert (SENSOR/"NetworkProtocol.h").read_bytes()==(GATEWAY/"NetworkProtocol.h").read_bytes(), "Transport copies differ"
assert (SENSOR/"NetworkPolicy.h").read_bytes()==(GATEWAY/"NetworkPolicy.h").read_bytes(), "Policy copies differ"
link=HERE/("tests/test_"+suite+".ld")
link.write_text("ENTRY(run_tests)\nSECTIONS { . = 0x08000000; .text : { *(.text*) *(.rodata*) } .ARM.exidx : { *(.ARM.exidx*) } . = 0x20000000; .data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } _end = .; end = .; }\n")
elf=HERE/("tests/test_"+suite+".elf")
cmd=[str(COMPILER),"-std=gnu11","-mcpu=cortex-m0plus","-mthumb","-O1","-g","-Wall","-Wextra","-Werror",
     "-ffunction-sections","-fdata-sections","-I"+str(HERE/"tests"),"-I"+str(GATEWAY),"-I"+str(SENSOR),
     str(HERE/("tests/test_"+suite+".c")),str(ROOT/"Mainboard MonoChip/Core/Src/FRAM.c"),"-nostartfiles","--specs=nano.specs","--specs=nosys.specs",
     "-T"+str(link),"-Wl,--gc-sections","-o",str(elf),"-lm"]
build=subprocess.run(cmd,capture_output=True,text=True)
(HERE/(suite+"-tests-build.log")).write_text(build.stdout+build.stderr,encoding="utf-8")
if build.returncode:
    print(build.stderr[-4000:]);raise SystemExit(build.returncode)
cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
cpu.mem_map(0x08000000,0x200000);cpu.mem_map(0x20000000,0x200000)
with elf.open("rb") as handle:
    executable=ELFFile(handle)
    for segment in executable.iter_segments():
        if segment["p_type"]=="PT_LOAD" and segment["p_filesz"]:cpu.mem_write(segment["p_vaddr"],segment.data())
    symbols={s.name:s["st_value"] for s in executable.get_section_by_name(".symtab").iter_symbols()}
cpu.reg_write(UC_ARM_REG_SP,0x201ff000);cpu.reg_write(UC_ARM_REG_LR,0x081ff001)
cpu.emu_start(symbols["run_tests"]|1,0x081ff000,timeout=60000000,count=200000000)
read=lambda name:struct.unpack("<I",cpu.mem_read(symbols[name],4))[0]
result={"groups_passed":read("test_count"),"failure_line":read("failure_line"),"finished":read("finished"),
        "execution":"Cortex-M0+ production network runtime; simulated clock, radio and I2C, no RF or flashing" if args.runtime else "Cortex-M0+ transport, persistent association and atomic queue; simulated I2C, no RF or flashing",
        "sha256":{str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in
            [SENSOR/"NetworkProtocol.h",SENSOR/"NetworkAssociation.h",SENSOR/"NetworkSensor.h",SENSOR/"NetworkPolicy.h",
             GATEWAY/"NetworkGateway.h",GATEWAY/"NetworkHttp.h",GATEWAY/"MainboardHealth.h",GATEWAY/"FramQueue.h",
             ROOT/"Mainboard MonoChip/Core/Src/FRAM.c",HERE/("tests/test_"+suite+".c")]}}
if args.runtime:result["diagnostics"]=struct.unpack("<8I",cpu.mem_read(symbols["diagnostics"],32))
(HERE/(suite+"-test-results.json")).write_text(json.dumps(result,indent=2),encoding="utf-8")
print(json.dumps(result,indent=2))
if result["failure_line"] or not result["finished"] or result["groups_passed"]!=(15 if args.runtime else 9):raise SystemExit(1)
