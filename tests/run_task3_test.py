"""Run compiled ARM state-machine tests (requires unicorn and pyelftools)."""
from pathlib import Path
import subprocess
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_PC
from elftools.elf.elffile import ELFFile

root = Path(__file__).resolve().parents[1]
compiler = 'D:/ti/ccs2050/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe'
subprocess.run([compiler, '-mcpu=cortex-m0plus', '-mthumb', '-mfloat-abi=soft',
                '-O1', '-Iuser_driver', 'tests/task3_test.c',
                '-Wl,-ltests/task1_test.cmd', '-Wl,--rom_model',
                '-o', 'Debug/task3_test.out'], cwd=root, check=True)
u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
u.mem_map(0x10000, 0x10000)
u.mem_map(0x20200000, 0x10000)
with (root / 'Debug/task3_test.out').open('rb') as f:
    elf = ELFFile(f)
    for section in elf.iter_sections():
        if section['sh_flags'] & 2 and section['sh_type'] != 'SHT_NOBITS' and section['sh_size']:
            u.mem_write(section['sh_addr'], section.data())
    entry = elf.get_section_by_name('.symtab').get_symbol_by_name('task_test')[0]['st_value']
u.reg_write(UC_ARM_REG_SP, 0x2020fff0)
u.reg_write(UC_ARM_REG_LR, 0x1fff1)
# Multiple 12-16 second scenarios now exercise complete bias cycles.
u.emu_start(entry | 1, 0x1fff0, count=250000000)
assert u.reg_read(UC_ARM_REG_PC) == 0x1fff0, 'Test did not finish'
result = u.reg_read(UC_ARM_REG_R0)
assert result == 0, f'Task3 test failed at C line {result}'
print('PASS: Task3 cycle bias, time weighting, warmup, anti-windup, limits, scoring, stale data, restart and wrap')
