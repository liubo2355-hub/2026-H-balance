"""Compile the real Cortex-M0+ encoder; decode its emitted wire packet in Python."""
from pathlib import Path
import subprocess
import sys
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_PC
from elftools.elf.elffile import ELFFile

root=Path(__file__).resolve().parents[1]
compiler='D:/ti/ccs2050/ccs/tools/compiler/ti-cgt-armllvm_4.0.4.LTS/bin/tiarmclang.exe'
subprocess.run([compiler,'-mcpu=cortex-m0plus','-mthumb','-mfloat-abi=soft','-O1',
    '-Iuser_driver','tests/task3_diag_test.c','-Wl,-ltests/task1_test.cmd','-Wl,--rom_model',
    '-o','Debug/task3_diag_test.out'],cwd=root,check=True)
u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
u.mem_map(0x10000,0x10000);u.mem_map(0x20200000,0x10000)
with (root/'Debug/task3_diag_test.out').open('rb') as file:
    elf=ELFFile(file)
    for section in elf.iter_sections():
        if section['sh_flags']&2 and section['sh_type']!='SHT_NOBITS' and section['sh_size']:
            u.mem_write(section['sh_addr'],section.data())
    symbols=elf.get_section_by_name('.symtab')
    entry=symbols.get_symbol_by_name('task_test')[0]['st_value']
    fixture=symbols.get_symbol_by_name('diagnostic_fixture')[0]['st_value']
u.reg_write(UC_ARM_REG_SP,0x2020fff0);u.reg_write(UC_ARM_REG_LR,0x1fff1)
u.emu_start(entry|1,0x1fff0,count=50000000)
assert u.reg_read(UC_ARM_REG_PC)==0x1fff0,'Test did not finish'
assert u.reg_read(UC_ARM_REG_R0)==0,f'C test failed at line {u.reg_read(UC_ARM_REG_R0)}'
wire=bytes(u.mem_read(fixture,98)).decode('ascii')
sys.path.insert(0,str(root/'serial_monitor'))
from diagnostic import decode_diagnostic
from server import FrameParser
values=decode_diagnostic(wire.strip().rstrip(';'))
expected=dict(capture_ms=1022,receive_ms=1017,camera_ms=0xfffffff0,camera_sequence=65535,
    task_elapsed_ms=17,tracking_samples=1,firmware_dropped=0,tracking_violations=1,
    ctrl_dt=20,measurement_age_ms=5,ball_pos=-12,ball_vel=-99,profile_velocity=-98.7,
    reference_position=3.25,reference_velocity=125.6,pid_raw=-12.34,pid_out=-10.5,
    angle=39.2,target_angle=49.7,p_out=1.23,d_out=-2.34,ff_out=.56,bias_deg=.78,
    tracking_error=15.25,tracking_max_error=20.75,vision_status=7,value_clipped=0,
    command_limited=1,saturated=0,angle_err=10.5)
for key,value in expected.items():
    assert abs(values[key]-value)<1e-6,(key,values[key],value)
rows,bad=FrameParser().feed(wire.encode())
assert len(rows)==1 and bad==0 and rows[0][1]==values
print('PASS: ARM diagnostic queue, overflow, restart, CRC, scaling and Python wire compatibility')
