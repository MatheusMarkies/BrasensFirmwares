from pathlib import Path
import subprocess,struct,json
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC
HERE=Path(__file__).resolve().parent
ROOT=Path(r'D:\BrasensFirmwares')
BIN=Path(r'C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin')
link=HERE/'tests/test.ld'
link.write_text('ENTRY(run_tests)\nSECTIONS { . = 0x08000000; .text : { *(.text*) *(.rodata*) } .ARM.exidx : { *(.ARM.exidx*) } . = 0x20000000; .data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } _end = .; end = .; }\n')
elf=HERE/'tests/test_delivery.elf'
cmd=[str(BIN/'arm-none-eabi-gcc.exe'),'-std=gnu11','-mcpu=cortex-m0plus','-mthumb','-O1','-g','-Wall','-Wextra','-Werror',
     '-ffunction-sections','-fdata-sections','-I'+str(HERE/'tests'),'-I'+str(ROOT/'Mainboard MonoChip/Core/Inc'),'-I'+str(ROOT/'VibSensor 3.0 HAL/Core/Inc'),
     str(HERE/'tests/test_delivery.c'),str(ROOT/'Mainboard MonoChip/Core/Src/FRAM.c'),'-nostartfiles','--specs=nano.specs','--specs=nosys.specs',
     '-T'+str(link),'-Wl,--gc-sections','-u','_printf_float','-o',str(elf),'-lm']
build=subprocess.run(cmd,capture_output=True,text=True)
(HERE/"arm-tests-build.log").write_text(build.stdout+build.stderr,encoding="utf-8")
if build.returncode:
    print(build.stderr[-3000:]);raise SystemExit(build.returncode)
cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
cpu.mem_map(0x08000000,0x200000);cpu.mem_map(0x20000000,0x200000)
with elf.open('rb') as f:
    image=ELFFile(f)
    for segment in image.iter_segments():
        if segment['p_type']=='PT_LOAD' and segment['p_filesz']:cpu.mem_write(segment['p_vaddr'],segment.data())
    syms={s.name:s['st_value'] for s in image.get_section_by_name('.symtab').iter_symbols()}
stack=0x201ff000;stop=0x081ff000
cpu.reg_write(UC_ARM_REG_SP,stack);cpu.reg_write(UC_ARM_REG_LR,stop|1)
cpu.emu_start(syms['run_tests']|1,stop,timeout=120000000,count=1000000000)
read=lambda name:struct.unpack('<I',cpu.mem_read(syms[name],4))[0]
result={'groups_passed':read('test_count'),'failure_line':read('failure_line'),'finished':read('finished'),'compiler':str(BIN/'arm-none-eabi-gcc.exe'),'execution':'ARM Cortex-M code under Unicorn with simulated I2C FRAM'}
(HERE/'arm-test-results.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
if result['failure_line'] or not result['finished'] or result['groups_passed']!=10:raise SystemExit(1)
