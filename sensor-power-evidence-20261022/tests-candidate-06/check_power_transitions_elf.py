"""Run reviewed production main/LoRa/power code with explicit peripheral fixtures.

The instrumented ELF retains static reader symbols. Radio, I2C, RTC advances,
and register I/O are simulated; these checks do not validate physical timing.
"""
from pathlib import Path
import hashlib
import json
import struct
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK

HERE = Path(__file__).resolve().parent
ELF = HERE / "measurement-fixture/sensor-measurement-fixture.elf"
cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
for address, size in [(0x08000000, 0x10000), (0x20000000, 0x2000),
                      (0x40000000, 0x30000), (0xE000E000, 0x2000)]:
    cpu.mem_map(address, size)
with ELF.open("rb") as handle:
    executable = ELFFile(handle)
    for segment in executable.iter_segments():
        if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
            cpu.mem_write(segment["p_vaddr"], segment.data())
    symbols = {symbol.name: symbol["st_value"] for symbol in executable.get_section_by_name(".symtab").iter_symbols()}
    mode_offset = None
    for cu in executable.get_dwarf_info().iter_CUs():
        for die in cu.iter_DIEs():
            if die.tag == "DW_TAG_structure_type" and die.attributes.get("DW_AT_name") and die.attributes["DW_AT_name"].value == b"LoRa_setting":
                for member in die.iter_children():
                    if member.attributes.get("DW_AT_name") and member.attributes["DW_AT_name"].value == b"current_mode":
                        mode_offset = member.attributes["DW_AT_data_member_location"].value
                        break
assert mode_offset is not None

groups = []
clock_ms = 0
hal_tick = 0
idle_advance = True
fail_access = 0
temperature_fault = ""
radio_mode = 0x80
radio_version = 0x12
accesses = []
idle_calls = []
shallow_calls = 0
radio_calls = []
mmio_writes = []
gpio_calls = []
temperature_calls = []

def u32(address):
    return struct.unpack("<I", cpu.mem_read(address, 4))[0]

def put32(address, value):
    cpu.mem_write(address, struct.pack("<I", value & 0xFFFFFFFF))

def returned(value=0):
    cpu.reg_write(UC_ARM_REG_R0, value)
    cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

def intercept(uc, address, size, unused):
    global clock_ms, hal_tick, shallow_calls
    r0, r1, r2, r3 = [uc.reg_read(register) for register in (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)]
    name = hooked[address]
    if name == "SensorTime_NowMs":
        returned(clock_ms)
    elif name == "SensorPower_IdleUntil":
        remaining = (r0 - clock_ms) & 0xFFFFFFFF
        assert remaining < 0x80000000 and r1 == 1, (remaining, r1)
        idle_calls.append((clock_ms, r0))
        if idle_advance:
            clock_ms = (clock_ms + min(100, remaining)) & 0xFFFFFFFF
        returned()
    elif name == "SensorPower_WaitForInterrupt":
        shallow_calls += 1
        clock_ms = (clock_ms + 1) & 0xFFFFFFFF
        hal_tick = (hal_tick + 1) & 0xFFFFFFFF
        returned()
    elif name == "HAL_GetTick":
        returned(hal_tick)
    elif name == "HAL_Delay":
        hal_tick = (hal_tick + r0) & 0xFFFFFFFF
        clock_ms = (clock_ms + r0) & 0xFFFFFFFF
        returned()
    elif name in ("KX122_WriteRegister", "KX122_ReadRegister"):
        accesses.append((clock_ms, "write" if name.endswith("WriteRegister") else "read", r1, r2))
        failed = bool(fail_access and len(accesses) == fail_access)
        if name.endswith("ReadRegister") and not failed:
            assert r1 == 0x17
            cpu.mem_write(r2, b"\x00")
        returned(1 if failed else 0)
    elif name == "LoRa_read":
        radio_calls.append(("read", r1))
        assert r1 in (0x01, 0x42)
        returned(radio_mode if r1 == 0x01 else radio_version)
    elif name == "LoRa_write":
        radio_calls.append(("write", r1, r2)); returned()
    elif name == "LoRa_gotoMode":
        radio_calls.append(("mode", r1)); put32(r0 + mode_offset, r1); returned()
    elif name == "LoRa_isvalid":
        returned(1)
    elif name == "HAL_GPIO_WritePin":
        gpio_calls.append((hal_tick, "write", r1, r2)); returned()
    elif name == "HAL_GPIO_Init":
        pin, mode, pull, speed = struct.unpack("<4I", cpu.mem_read(r1, 16))
        gpio_calls.append((hal_tick, "init", pin, mode, pull, speed)); returned()
    elif name in ("MCP9808_Wake", "MCP9808_ReadTemperature", "MCP9808_Shutdown"):
        temperature_calls.append((clock_ms, name))
        failed = temperature_fault == name
        if name == "MCP9808_ReadTemperature" and not failed:
            cpu.mem_write(r1, struct.pack("<d", -5.0))
        returned(1 if failed else 0)
    else:
        returned()

names = ["SensorTime_NowMs", "SensorPower_IdleUntil", "SensorPower_WaitForInterrupt", "HAL_GetTick", "HAL_Delay",
         "HAL_IWDG_Refresh", "HAL_UART_Transmit", "KX122_WriteRegister", "KX122_ReadRegister",
         "LoRa_read", "LoRa_write", "LoRa_gotoMode", "LoRa_isvalid", "HAL_GPIO_WritePin", "HAL_GPIO_Init",
         "MCP9808_Wake", "MCP9808_ReadTemperature", "MCP9808_Shutdown"]
hooked = {symbols[name] & ~1: name for name in names}
for address in hooked:
    cpu.hook_add(UC_HOOK_CODE, intercept, begin=address, end=address)

def record_write(uc, access, address, size, value, unused):
    if address in (0x40010414, 0xE000E280):
        mmio_writes.append((address, value))
cpu.hook_add(UC_HOOK_MEM_WRITE, record_write)

def call(name, *arguments):
    cpu.reg_write(UC_ARM_REG_SP, 0x20002000)
    cpu.reg_write(UC_ARM_REG_LR, 0x0800FFF1)
    for register, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), arguments):
        cpu.reg_write(register, value)
    cpu.emu_start(symbols[name] | 1, 0x0800FFF0, timeout=10000000, count=10000000)
    assert cpu.reg_read(UC_ARM_REG_PC) == 0x0800FFF0
    return cpu.reg_read(UC_ARM_REG_R0)

def reset(start=1000):
    global clock_ms, hal_tick, shallow_calls, fail_access, idle_advance, temperature_fault
    clock_ms = hal_tick = start
    shallow_calls = fail_access = 0
    idle_advance = True
    temperature_fault = ""
    accesses.clear(); idle_calls.clear(); radio_calls.clear(); mmio_writes.clear(); gpio_calls.clear(); temperature_calls.clear()
    cpu.reg_write(UC_ARM_REG_PRIMASK, 0)

# Execute the actual linked HAL debug and PWR implementations, with MMIO memory.
reset(); put32(0x40015804, 0xA5A50007); put32(0x40007000, 0x500)
call("SensorPower_Init", 0, 0)
assert u32(0x40015804) == 0xA5A50000
assert u32(0x40007000) & 0x700 == 0x300
groups.append("actual HAL clears debug retention and enables ULP with FWU disabled")

# A failed/absent radio must not keep a stale software/EXTI event awake.
for mask in (0, 1):
    reset(); cpu.mem_write(symbols["sensorRadioReady"], b"\x00")
    call("SensorPower_RadioEvent"); cpu.reg_write(UC_ARM_REG_PRIMASK, mask)
    assert call("Sensor_RadioSleep") == 1
    assert bytes(cpu.mem_read(symbols["radioEvent"], 1)) == b"\x00"
    assert cpu.reg_read(UC_ARM_REG_PRIMASK) == mask
    assert (0x40010414, 2) in mmio_writes and (0xE000E280, 32) in mmio_writes
    assert not radio_calls
groups.append("absent radio clears stale event and pending IRQ while preserving PRIMASK")

reset(); cpu.mem_write(symbols["sensorRadioReady"], b"\x01"); call("SensorPower_RadioEvent")
put32(symbols["myLoRa"] + mode_offset, 5); radio_mode = 0
assert call("Sensor_RadioSleep") == 0
assert bytes(cpu.mem_read(symbols["sensorRadioReady"], 1)) == b"\x00"
assert bytes(cpu.mem_read(symbols["radioEvent"], 1)) == b"\x00"
assert u32(symbols["sensorRadioRetryDue"]) == 6000 and u32(symbols["powerDiagnostics"] + 16) == 8
assert not any(row[0] == "write" for row in radio_calls)
groups.append("lost radio configuration clears event and retains five-second recovery")

reset(); cpu.mem_write(symbols["sensorRadioReady"], b"\x01"); call("SensorPower_RadioEvent")
radio_mode = 0x80
assert call("Sensor_RadioSleep") == 1
assert ("write", 0x12, 0xFF) in radio_calls
assert bytes(cpu.mem_read(symbols["radioEvent"], 1)) == b"\x00"
groups.append("verified radio sleep clears expired response IRQ")

# The production reset waits use WFI and preserve the required reset pulse/release.
reset(); call("LoRa_reset", symbols["myLoRa"])
assert shallow_calls == 13 and hal_tick == 1013
assert gpio_calls[0][1] == "write" and gpio_calls[0][3] == 0
assert gpio_calls[1][1] == "init" and gpio_calls[1][3] == 0x11
assert gpio_calls[2][0] == 1002 and gpio_calls[2][3] == 0
groups.append("radio reset uses one-ms low and ten-ms released wait, each with one-tick margin with WFI")
reset(); radio_version = 0
assert call("LoRa_init", symbols["myLoRa"]) == 404 and radio_calls == [("read", 0x42)]
groups.append("absent radio exits initialization before configuration writes")

# Configure in standby, then wait after the final PC1 transition and discard startup data.
for start, shallow in ((1000, False), (0xFFFFFF00, False), (1000, True)):
    reset(start); idle_advance = not shallow
    assert call("KX122_ConfigFIFO_Interrupt", symbols["hspi2"]) == 0
    writes = [(row[2], row[3]) for row in accesses if row[1] == "write"]
    assert writes == [(0x18, 0), (0x1C, 0x30), (0x1F, 0x20), (0x3E, 0x80),
                      (0x3A, 0x2C), (0x3B, 0xE4), (0x18, 0xF0), (0x3E, 0x80)]
    assert accesses[-1][1:3] == ("read", 0x17)
    assert (accesses[-2][0] - accesses[-3][0]) & 0xFFFFFFFF == 1306
    assert len(idle_calls) >= 13 and (not shallow or shallow_calls == 1306), (start, shallow, len(idle_calls), shallow_calls)
    assert all(not (row[1] == "write" and row[2] == 0x3B) for row in accesses[7:])
groups.append("FIFO configuration waits after final PC1, clears startup samples, supports rollover and shallow fallback")
for failure in range(1, 10):
    reset(); fail_access = failure
    assert call("KX122_ConfigFIFO_Interrupt", symbols["hspi2"]) == 1 and len(accesses) == failure
groups.append("every FIFO configuration or final release bus failure aborts immediately")

out = 0x20001600
for start, shallow in ((1000, False), (0xFFFFFF80, False), (1000, True)):
    reset(start); idle_advance = not shallow
    assert call("readTemperature", symbols["hi2c1"], out) == 0
    assert struct.unpack("<d", cpu.mem_read(out, 8))[0] == -5.0
    assert [row[1] for row in temperature_calls] == ["MCP9808_Wake", "MCP9808_ReadTemperature", "MCP9808_Shutdown"]
    assert (temperature_calls[1][0] - temperature_calls[0][0]) & 0xFFFFFFFF == 300
    assert len(idle_calls) >= 3 and (not shallow or shallow_calls == 300)
groups.append("temperature conversion retains settling time across STOP, rollover and shallow fallback")
reset(); temperature_fault = "MCP9808_Wake"
assert call("readTemperature", symbols["hi2c1"], out) == 1 and len(temperature_calls) == 1 and not idle_calls
reset(); temperature_fault = "MCP9808_ReadTemperature"
assert call("readTemperature", symbols["hi2c1"], out) == 1 and temperature_calls[-1][1] == "MCP9808_Shutdown"
groups.append("temperature wake failure aborts and read failure still shuts down the converter")

result = {"groups_passed": len(groups), "checks": groups, "elf": str(ELF),
          "elf_sha256": hashlib.sha256(ELF.read_bytes()).hexdigest(),
          "execution": "production ARM main/LoRa/power/HAL under Unicorn with simulated peripheral/timing fixtures",
          "physical_timing_validated": False, "flashed": False}
(HERE / "power-transitions-elf-results.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
print(json.dumps(result, indent=2))
