"""Production transport/journal tests including a final receipt missed during radio Sleep."""
from pathlib import Path
import subprocess,struct,json,hashlib
from elftools.elf.elffile import ELFFile
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_LR
HERE=Path(__file__).resolve().parent;WORK=Path('C:\\Users\\Matheus Markies\\Documents\\ChatGPT\\Analise de Vibração');ROOT=Path(r'D:\BrasensFirmwares')
GCC=Path(r'C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin\arm-none-eabi-gcc.exe')
link=HERE/'receipts.ld';link.write_text('ENTRY(run_tests)\nSECTIONS { . = 0x08000000; .text : { *(.text*) *(.rodata*) } .ARM.exidx : { *(.ARM.exidx*) } . = 0x20000000; .data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } _end = .; end = .; }\n')
elf=HERE/'receipts.elf'
command=[str(GCC),'-std=gnu11','-mcpu=cortex-m0plus','-mthumb','-O1','-g','-Wall','-Wextra','-Werror','-ffunction-sections','-fdata-sections','-I'+str(WORK/'firmware-verification/tests'),'-I'+str(ROOT/'Mainboard MonoChip/Core/Inc'),'-I'+str(ROOT/'VibSensor 3.0 HAL/Core/Inc'),str(HERE/'test_late_receipt.c'),str(ROOT/'Mainboard MonoChip/Core/Src/FRAM.c'),'-nostartfiles','--specs=nano.specs','--specs=nosys.specs','-T'+str(link),'-Wl,--gc-sections','-o',str(elf),'-lm']
build=subprocess.run(command,capture_output=True,text=True);(HERE/'receipts-build.log').write_text(build.stdout+build.stderr,encoding='utf-8')
if build.returncode:print(build.stderr);raise SystemExit(build.returncode)
cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS);cpu.mem_map(0x08000000,0x200000);cpu.mem_map(0x20000000,0x200000)
with elf.open('rb') as f:
    image=ELFFile(f)
    for segment in image.iter_segments():
        if segment['p_type']=='PT_LOAD' and segment['p_filesz']:cpu.mem_write(segment['p_vaddr'],segment.data())
    symbols={s.name:s['st_value'] for s in image.get_section_by_name('.symtab').iter_symbols()}
cpu.reg_write(UC_ARM_REG_SP,0x201FF000);cpu.reg_write(UC_ARM_REG_LR,0x081FF001)
cpu.emu_start(symbols['run_tests']|1,0x081FF000,timeout=60000000,count=200000000)
read=lambda n:struct.unpack('<I',cpu.mem_read(symbols[n],4))[0]
result={'groups_passed':read('test_count'),'new_groups':2,'failure_line':read('failure_line'),'finished':read('finished'),'execution':'ARM production network and v2 journal; simulated clock, radio and FRAM, including lost late C, retransmission, wrong CRC and late P; no physical RF proof','fixture_sha256':hashlib.sha256((HERE/'test_late_receipt.c').read_bytes()).hexdigest()}
(HERE/'receipts-results.json').write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))
if result['failure_line'] or not result['finished'] or result['groups_passed']!=17:raise SystemExit(1)
