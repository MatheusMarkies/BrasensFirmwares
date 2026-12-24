"""Execute real power/time modules on ARM; HAL, IRQ timing and MMIO are simulated."""
from pathlib import Path
import subprocess,struct,json,hashlib
from elftools.elf.elffile import ELFFile
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_LR
HERE=Path(__file__).resolve().parent
ROOT=Path(r'D:\BrasensFirmwares\VibSensor 3.0 HAL')
GCC=Path(r'C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin\arm-none-eabi-gcc.exe')
link=HERE/'power.ld'
link.write_text('ENTRY(run_tests)\nSECTIONS { . = 0x08000000; .text : { *(.text*) *(.rodata*) } .ARM.exidx : { *(.ARM.exidx*) } . = 0x20000000; .data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } _end = .; end = .; }\n')
sources=[HERE/'test_sensor_power.c',ROOT/'Core/Src/SensorTime.c',ROOT/'Core/Src/SensorPower.c']
elf=HERE/'power.elf'
includes=['Core/Inc','Drivers/STM32L0xx_HAL_Driver/Inc','Drivers/STM32L0xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Device/ST/STM32L0xx/Include','Drivers/CMSIS/Include']
command=[str(GCC),'-std=gnu11','-mcpu=cortex-m0plus','-mthumb','-O1','-g','-Wall','-Wextra','-Werror','-DSTM32L053xx','-DUSE_HAL_DRIVER','-DBRASENS_SENSOR_DEBUG=0','-ffunction-sections','-fdata-sections',*[str(s) for s in sources],*['-I'+str(ROOT/i) for i in includes],'-nostartfiles','--specs=nano.specs','--specs=nosys.specs','-T'+str(link),'-Wl,--gc-sections','-o',str(elf)]
build=subprocess.run(command,capture_output=True,text=True)
(HERE/'power-build.log').write_text(build.stdout+build.stderr,encoding='utf-8')
if build.returncode:print(build.stderr);raise SystemExit(build.returncode)
cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for address,size in [(0x08000000,0x10000),(0x20000000,0x10000),(0x40000000,0x30000),(0xE000E000,0x2000)]:cpu.mem_map(address,size)
with elf.open('rb') as f:
    image=ELFFile(f)
    for segment in image.iter_segments():
        if segment['p_type']=='PT_LOAD' and segment['p_filesz']:cpu.mem_write(segment['p_vaddr'],segment.data())
    symbols={s.name:s['st_value'] for s in image.get_section_by_name('.symtab').iter_symbols()}
cpu.reg_write(UC_ARM_REG_SP,0x2000F000);cpu.reg_write(UC_ARM_REG_LR,0x0800F001)
cpu.emu_start(symbols['run_tests']|1,0x0800F000,timeout=60000000,count=50000000)
read=lambda n:struct.unpack('<I',cpu.mem_read(symbols[n],4))[0]
result={'groups_passed':read('test_count'),'failure_line':read('failure_line'),'finished':read('finished'),'execution':'Cortex-M0+ production SensorTime/SensorPower/SensorCaptureSchedule; simulated RTC, clocks, watchdog, bus state and IRQs; no hardware proof','source_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources+[ROOT/'Core/Inc/SensorPowerPolicy.h',ROOT/'Core/Inc/SensorCaptureSchedule.h']}}
(HERE/'power-results.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
if result['failure_line'] or not result['finished'] or result['groups_passed']!=24:raise SystemExit(1)
