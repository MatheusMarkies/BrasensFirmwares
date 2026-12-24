"""Exercise production sensor functions as ARM code with explicit SPI/I2C/timer fixtures."""
from pathlib import Path
import json, struct,sys
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC
HERE=Path(__file__).resolve().parent
elf=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else HERE/'artifacts/VibSensor-fifo-candidate.elf'
cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
cpu.mem_map(0x08000000,0x10000);cpu.mem_map(0x20000000,0x2000);cpu.mem_map(0x40000000,0x1000)
cpu.mem_map(0x40003000,0x1000)
with elf.open('rb') as handle:
    executable=ELFFile(handle)
    for segment in executable.iter_segments():
        if segment['p_type']=='PT_LOAD' and segment['p_filesz']:cpu.mem_write(segment['p_vaddr'],segment.data())
    symbols={s.name:s['st_value'] for s in executable.get_section_by_name('.symtab').iter_symbols()}
cpu.mem_write(symbols['htim2'],struct.pack('<I',0x40000000))
cpu.mem_write(symbols['hspi2'],struct.pack('<I',0x40003800))
cpu.mem_write(0x40003808,struct.pack('<I',3))
clock=0; tick=0; fault=''; transfers=[]; sample=0; receive_register=0
spi_register=None;spi_offset=0;spi_response=0;spi_payload=[]
def elapsed(us):
    global clock
    clock=(clock+us)&0xFFFF;cpu.mem_write(0x40000024,struct.pack('<I',clock))
def returned(value=0):
    cpu.reg_write(UC_ARM_REG_R0,value);cpu.reg_write(UC_ARM_REG_PC,cpu.reg_read(UC_ARM_REG_LR))
def intercept(uc,address,size,unused):
    global tick,sample,receive_register,spi_register,spi_offset,spi_payload
    r0,r1,r2,r3=[uc.reg_read(r) for r in (UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3)]
    if address==(symbols['HAL_GetTick']&~1):tick+=1;returned(tick)
    elif address==(symbols['HAL_GPIO_WritePin']&~1):
        assert r1==0x1000
        if r2==0:
            spi_register=None;spi_offset=0;spi_payload=[]
            uc.mem_write(0x40003808,struct.pack('<I',0 if fault=='tx_stall' else 3))
        elif spi_register==0x3F:
            transfers.append(spi_offset);sample+=spi_offset//6
            if fault=='late':elapsed(400)
        returned()
    elif address==(symbols['HAL_SPI_TransmitReceive']&~1):
        raise AssertionError('Dedicated SPI reader must receive every transmitted byte directly')
    elif address==(symbols['HAL_SPI_Transmit']&~1):
        assert r2==1 and bytes(uc.mem_read(r1,1))==b'\xBF';elapsed(10);returned()
    elif address==(symbols['HAL_SPI_Receive']&~1):
        assert 0<r2<=18 and r2%6==0;transfers.append(r2)
        raw=[]
        for i in range(r2//6):raw.extend([sample,-sample,1000+sample]);sample+=1
        uc.mem_write(r1,struct.pack('<'+'h'*len(raw),*raw));elapsed(400 if fault=='late' else 3*r2+10)
        returned(1 if fault=='spi_payload' else 0)
    elif address==(symbols['HAL_I2C_Mem_Read']&~1):
        sp=uc.reg_read(UC_ARM_REG_SP);pointer,length=struct.unpack('<II',uc.mem_read(sp,8))
        assert r1==0x6C and r2==4 and r3==1 and length==2
        uc.mem_write(pointer,b'\x4B\x40' if fault!='soc_range' else b'\x65\x00');returned(1 if fault=='i2c' else 0)
    elif address==(symbols['HAL_I2C_Master_Transmit']&~1):
        assert r1==0x30 and r3==1;receive_register=bytes(uc.mem_read(r2,1))[0];returned()
    elif address==(symbols['HAL_I2C_Master_Receive']&~1):
        assert r1==0x30 and r3==(1 if receive_register==8 else 2)
        uc.mem_write(r2,b'\x03' if receive_register==8 else b'\x1F\xB0');returned(1 if fault=='i2c' else 0)
    else:returned()
for name in ['HAL_GetTick','HAL_IWDG_Refresh','HAL_GPIO_WritePin','HAL_SPI_TransmitReceive','HAL_SPI_Transmit','HAL_SPI_Receive',
             'HAL_I2C_Mem_Read','HAL_I2C_Master_Transmit','HAL_I2C_Master_Receive']:
    address=symbols[name]&~1;cpu.hook_add(UC_HOOK_CODE,intercept,begin=address,end=address)

def peripheral_write(uc,access,address,size,value,unused):
    global spi_register,spi_offset,spi_response,spi_payload
    if address!=0x4000380C:return
    elapsed(2)
    if spi_register is None:
        spi_register=value&0x7F;spi_response=0
        if spi_register==0x3F:
            spi_payload=list(struct.pack('<'+'h'*12,*[v for i in range(4) for v in (sample+i,-sample-i,1000+sample+i)]))
        if fault=='spi_status' or (fault=='spi_payload' and spi_register==0x3F):
            uc.mem_write(0x40003808,struct.pack('<I',0x43))
        elif fault=='rx_stall':uc.mem_write(0x40003808,struct.pack('<I',2))
    else:
        assert value==0
        if spi_register==0x3F:spi_response=spi_payload[spi_offset]
        else:
            assert spi_register in (0x13,0x17)
            spi_response=0x40 if fault=='full' else 0x10 if spi_register==0x13 and fault!='no_drdy' else 0
        spi_offset+=1

def peripheral_read(uc,access,address,size,value,unused):
    if address==0x4000380C:uc.mem_write(address,bytes([spi_response]))
    elif address==0x40000024 and fault in ('tx_stall','rx_stall'):elapsed(25)

cpu.hook_add(UC_HOOK_MEM_WRITE,peripheral_write,begin=0x4000380C,end=0x4000380F)
cpu.hook_add(UC_HOOK_MEM_READ,peripheral_read,begin=0x4000380C,end=0x4000380F)
cpu.hook_add(UC_HOOK_MEM_READ,peripheral_read,begin=0x40000024,end=0x40000027)
def call(name,*args):
    cpu.reg_write(UC_ARM_REG_SP,0x20002000);cpu.reg_write(UC_ARM_REG_LR,0x0800FFF1)
    for register,value in zip([UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2,UC_ARM_REG_R3],args):cpu.reg_write(register,value)
    cpu.emu_start(symbols[name]|1,0x0800FFF0,timeout=10000000,count=10000000)
    assert cpu.reg_read(UC_ARM_REG_PC)==0x0800FFF0
    return cpu.reg_read(UC_ARM_REG_R0)
buffer=0x20001600
assert call('KX122_ReadFifoAligned',symbols['hspi2'],buffer,31)==0
assert transfers==[24]*7+[18] and sample==31
assert struct.unpack('<hhh',cpu.mem_read(buffer+30*6,6))==(30,-30,1030)
for fault in ['spi_status','spi_payload','late','no_drdy','full','tx_stall','rx_stall']:
    transfers.clear();assert call('KX122_ReadFifoAligned',symbols['hspi2'],buffer,16)!=0
    assert len(transfers)<=1
fault='';assert call('MAX17048_ReadSOCPercent',symbols['hi2c1'],buffer)==0
assert struct.unpack('<f',cpu.mem_read(buffer,4))[0]==75.25
for fault in ['i2c','soc_range']:
    cpu.mem_write(buffer,struct.pack('<f',-1));assert call('MAX17048_ReadSOCPercent',symbols['hi2c1'],buffer)!=0
    assert struct.unpack('<f',cpu.mem_read(buffer,4))[0]==-1
fault='';assert call('MCP9808_ReadTemperature',symbols['hi2c1'],buffer)==0
assert struct.unpack('<d',cpu.mem_read(buffer,8))[0]==-5
fault='i2c';cpu.mem_write(buffer,struct.pack('<d',123));assert call('MCP9808_ReadTemperature',symbols['hi2c1'],buffer)!=0
assert struct.unpack('<d',cpu.mem_read(buffer,8))[0]==123
result={'elf':str(elf),'spi_reads_max_triplets':4,'drdy_alignment_and_300us_abort':True,'spi_error_and_stall_abort':True,
        'max17048_shifted_address':108,'soc_percent':75.25,'negative_temperature_c':-5,
        'physical_timing_validated':False,'hardware':'simulated'}
(HERE/'sensor-measurements-elf-results.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
