"""Execute candidate05/06 real ARM LoRa driver with simulated HAL/SPI/timing.

No serial ports or hardware access. These fixture ELFs must never be flashed.
SPI addresses/bytes/NSS and register transactions execute production functions;
only the HAL boundary and external radio/timer behavior are simulated.
"""
from pathlib import Path
import hashlib
import json
import struct
import subprocess
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC

HERE=Path(__file__).resolve().parent
ROOT=Path(r'D:\BrasensFirmwares\VibSensor 3.0 HAL')
GCC=Path(r'C:\ST\STM32CubeIDE_1.16.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712\tools\bin\arm-none-eabi-gcc.exe')
OUT=HERE/'lora-tx-comparison'
OUT.mkdir(exist_ok=True)
SOURCES={'candidate05':HERE/'LORA-candidate05.c','candidate06':ROOT/'Core/Src/LORA.c'}
LINK=OUT/'fixture.ld'
LINK.write_text('ENTRY(fixture_run)\nSECTIONS { . = 0x08000000; .text : { *(.text*) *(.rodata*) } .ARM.exidx : { *(.ARM.exidx*) } . = 0x20000000; .data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } _end = .; end = .; }\n')
INCLUDES=['Core/Inc','Drivers/STM32L0xx_HAL_Driver/Inc','Drivers/STM32L0xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Device/ST/STM32L0xx/Include','Drivers/CMSIS/Include']


def build(label,source):
    target=OUT/(label+'.elf')
    flags=['-std=gnu11','-mcpu=cortex-m0plus','-mthumb','-mfloat-abi=soft','-Os','-g3',
           '-fno-inline','-fno-ipa-cp','-fno-ipa-sra','-DSTM32L053xx','-DUSE_HAL_DRIVER',
           '-ffunction-sections','-fdata-sections',*['-I'+str(ROOT/path) for path in INCLUDES]]
    command=[str(GCC),*flags,str(source),str(HERE/'test_lora_tx_fixture.c'),'-nostartfiles',
             '--specs=nano.specs','--specs=nosys.specs','-T'+str(LINK),'-Wl,--gc-sections','-o',str(target)]
    result=subprocess.run(command,capture_output=True,text=True)
    (OUT/(label+'-build.log')).write_text(result.stdout+result.stderr,encoding='utf-8')
    if result.returncode:raise RuntimeError(result.stderr)
    return target


def run(elf,case):
    cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    for address,size in [(0x08000000,0x10000),(0x20000000,0x10000),(0x40000000,0x30000),(0xE000E000,0x2000)]:
        cpu.mem_map(address,size)
    with elf.open('rb') as handle:
        image=ELFFile(handle)
        for segment in image.iter_segments():
            if segment['p_type']=='PT_LOAD' and segment['p_filesz']:
                cpu.mem_write(segment['p_vaddr'],segment.data())
        symbols={symbol.name:symbol['st_value'] for symbol in image.get_section_by_name('.symtab').iter_symbols()}
    now=case.get('phase_us',0)
    began=now
    registers={0x01:0x80|case['mode'],0x40:0x23,0x0E:0x0A,0x12:0}
    cs=False
    address=None
    writing=False
    data_bytes=[]
    traces=[]
    transactions=[]
    poll_times=[]
    tx_start=None
    tx_done=False
    event_latched=case.get('initial_radio_event',False)
    waits=busy_calls=busy_us=yield_us=early_wakes=feeds=0

    def tick():return (case.get('initial_tick',1000)+now//1000)&0xFFFFFFFF
    def return_value(value=0):
        cpu.reg_write(UC_ARM_REG_R0,value)
        cpu.reg_write(UC_ARM_REG_PC,cpu.reg_read(UC_ARM_REG_LR))

    def on_hal(uc,where,size,unused):
        nonlocal now,cs,address,writing,data_bytes,tx_start,tx_done,event_latched
        nonlocal waits,busy_calls,busy_us,yield_us,early_wakes,feeds
        name=hooks[where]
        r0,r1,r2,r3=[uc.reg_read(reg) for reg in (UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3)]
        if name=='HAL_GetTick':
            return_value(tick())
        elif name=='HAL_Delay':
            until=(now//1000+r0+1)*1000
            busy_calls+=1;busy_us+=until-now;now=until;return_value()
        elif name=='SensorPower_WaitForInterrupt':
            waits+=1
            next_tick=(now//1000+1)*1000
            if event_latched:
                # Production SensorPower skips WFI on a latched radio event.
                until=min(now+10,next_tick)
                busy_us+=until-now;now=until;return_value();return
            until=next_tick
            if case.get('early_irq_us'):
                period=case['early_irq_us']
                until=min(until,(now//period+1)*period)
            if case.get('tx_done_irq') and tx_start is not None and not tx_done:
                done_at=tx_start+case['done_after_us']
                if now<done_at<=until:
                    until=done_at;event_latched=True
            if until<next_tick:early_wakes+=1
            yield_us+=until-now;now=until;return_value()
        elif name=='HAL_IWDG_Refresh':
            feeds+=1;return_value()
        elif name=='HAL_SPI_GetState':
            return_value(1) # HAL_SPI_STATE_READY
        elif name=='HAL_GPIO_WritePin':
            assert r1==0x10
            traces.append([now-began,'NSS',r2])
            if r2==0:
                assert not cs
                cs=True;address=None;data_bytes=[]
            else:
                assert cs
                transactions.append([now-began,'write' if writing else 'read',address,list(data_bytes)])
                cs=False
            return_value()
        elif name=='HAL_SPI_Transmit':
            assert cs
            payload=list(uc.mem_read(r1,r2))
            traces.append([now-began,'SPI_TX',payload,r3])
            if address is None:
                assert len(payload)==1
                address=payload[0]&0x7F;writing=bool(payload[0]&0x80)
            else:
                assert writing
                data_bytes+=payload
                if address!=0x00:
                    assert len(payload)==1
                    value=payload[0]
                    if address==0x12:
                        registers[address]=registers.get(address,0)&~value
                        if tx_start is not None and case.get('done_after_us') is not None and now-tx_start>=case['done_after_us']:
                            tx_done=True
                    else:registers[address]=value
                    if address==0x01 and value&7==3:
                        tx_start=now;tx_done=False
            return_value()
        elif name=='HAL_SPI_Receive':
            assert cs and not writing and r2==1
            if address==0x12:
                poll_times.append(now-began)
                done_after=case.get('done_after_us')
                if tx_start is not None and done_after is not None and now-tx_start>=done_after and not tx_done:
                    registers[0x12]=registers.get(0x12,0)|8
            payload=bytes([registers.get(address,0)])
            uc.mem_write(r1,payload);data_bytes+=list(payload)
            traces.append([now-began,'SPI_RX',list(payload),r3]);return_value()
        else:raise AssertionError(name)

    names=['HAL_GetTick','HAL_Delay','SensorPower_WaitForInterrupt','HAL_IWDG_Refresh',
           'HAL_SPI_GetState','HAL_GPIO_WritePin','HAL_SPI_Transmit','HAL_SPI_Receive']
    hooks={symbols[name]&~1:name for name in names if name in symbols}
    for where in hooks:cpu.hook_add(UC_HOOK_CODE,on_hal,begin=where,end=where)
    cpu.reg_write(UC_ARM_REG_SP,0x2000F000);cpu.reg_write(UC_ARM_REG_LR,0x0800FFF1)
    cpu.reg_write(UC_ARM_REG_R0,case['mode']);cpu.reg_write(UC_ARM_REG_R1,case['timeout'])
    cpu.emu_start(symbols['fixture_run']|1,0x0800FFF0,timeout=20000000,count=10000000)
    assert cpu.reg_read(UC_ARM_REG_PC)==0x0800FFF0
    final_mode=struct.unpack('<I',cpu.mem_read(symbols['fixture_final_mode'],4))[0]
    result={'return':cpu.reg_read(UC_ARM_REG_R0),'elapsed_us':now-began,'final_tick':tick(),
            'final_mode':final_mode,'registers':registers,'poll_times_us':poll_times,
            'trace':traces,'transactions':transactions,'HAL_Delay_calls':busy_calls,
            'WFI_service_calls':waits,'simulated_busy_wait_us':busy_us,
            'simulated_yielded_wait_us':yield_us,'early_wake_calls':early_wakes,'watchdog_feeds':feeds}
    assert not cs
    return result


CASES=[
 {'name':'immediate_TxDone_standby','mode':1,'timeout':20,'done_after_us':0},
 {'name':'delayed_TxDone_standby','mode':1,'timeout':20,'done_after_us':6500},
 {'name':'delayed_TxDone_from_sleep','mode':0,'timeout':20,'done_after_us':6500},
 {'name':'immediate_TxDone_from_sleep','mode':0,'timeout':20,'done_after_us':0},
 {'name':'timeout_three_polls','mode':1,'timeout':3,'done_after_us':None},
 {'name':'timeout_one_poll_from_sleep','mode':0,'timeout':1,'done_after_us':None},
 {'name':'uint32_tick_rollover','mode':0,'timeout':20,'done_after_us':6500,'initial_tick':0xFFFFFFFE},
 {'name':'near_tick_boundary_sleep','mode':0,'timeout':20,'done_after_us':6500,'phase_us':999},
 {'name':'early_nonlatched_interrupts','mode':1,'timeout':20,'done_after_us':6500,'early_irq_us':250},
 {'name':'TxDone_IRQ_latches_before_tick','mode':0,'timeout':20,'done_after_us':6500,'tx_done_irq':True},
 {'name':'preexisting_latched_radio_event','mode':1,'timeout':20,'done_after_us':6500,'initial_radio_event':True},
 {'name':'early_IRQ_timeout_rollover','mode':0,'timeout':3,'done_after_us':None,'early_irq_us':200,'initial_tick':0xFFFFFFFE,'phase_us':990},
]


def main():
    elfs={label:build(label,source) for label,source in SOURCES.items()}
    comparisons=[]
    for case in CASES:
        outcomes={label:run(elf,case) for label,elf in elfs.items()}
        left,right=outcomes['candidate05'],outcomes['candidate06']
        for key in ('return','elapsed_us','final_tick','final_mode','registers','poll_times_us','trace','transactions'):
            assert left[key]==right[key],(case['name'],key,left[key],right[key])
        assert right['final_mode']==case['mode']
        assert right['return']==(case['done_after_us'] is not None)
        if left['HAL_Delay_calls']:
            assert not right['HAL_Delay_calls'] and right['WFI_service_calls']>0
        assert any(row[1:] == ['write',0,[0,17,34,127,128,254,255]] for row in right['transactions'])
        comparisons.append({'case':case,'identical_SPI_NSS_bytes_registers_polling_return_elapsed':True,
            'result':right['return'],'elapsed_us':right['elapsed_us'],'poll_times_us':right['poll_times_us'],
            'candidate05_waits':{key:left[key] for key in ('HAL_Delay_calls','WFI_service_calls','simulated_busy_wait_us','simulated_yielded_wait_us')},
            'candidate06_waits':{key:right[key] for key in ('HAL_Delay_calls','WFI_service_calls','simulated_busy_wait_us','simulated_yielded_wait_us','early_wake_calls')}})
    output={'groups_passed':len(comparisons),'all_comparisons_passed':True,
            'execution':'real ARM Cortex-M0+ LoRa_transmit/read/write/readReg/writeReg/gotoMode/BurstWrite; simulated HAL SPI/NSS/tick/WFI, radio TxDone and IRQ timing',
            'physical_timing_or_energy_validated':False,'flashed':False,
            'source_sha256':{str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in [*SOURCES.values(),HERE/'test_lora_tx_fixture.c',Path(__file__)]},
            'elf_sha256':{str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in elfs.values()},'comparisons':comparisons}
    (OUT/'results.json').write_text(json.dumps(output,indent=2),encoding='utf-8')
    print(json.dumps(output,indent=2))


if __name__=='__main__':main()
