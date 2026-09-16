"""Build this project with its TI compiler and SysConfig-selected SDK."""
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "Debug"
SDK = Path("C:/TI/mspm0_sdk_2_11_00_07")
CCS = Path("D:/ti/ccs2050/ccs")
COMPILER = CCS / "tools/compiler/ti-cgt-armllvm_4.0.4.LTS"
BUILD.mkdir(exist_ok=True)

with (BUILD / "build.log").open("w", encoding="utf-8") as log:
    def run(args):
        result = subprocess.run([str(a) for a in args], cwd=BUILD,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        output = result.stdout.decode("utf-8", errors="replace")
        log.write(output)
        log.flush()
        print(output, end="")
        result.check_returncode()

    run([CCS / "utils/sysconfig_1.27.0/sysconfig_cli.bat", "-s",
         SDK / ".metadata/product.json", "--script", ROOT / "empty.syscfg",
         "-o", BUILD, "--compiler", "ticlang"])
    flags = ["@device.opt", "-march=thumbv6m", "-mcpu=cortex-m0plus",
             "-mfloat-abi=soft", "-mlittle-endian", "-mthumb", "-O0"]
    includes = [ROOT, BUILD, ROOT / "user_driver", ROOT / "vl53l0x/core/inc",
                ROOT / "vl53l0x/platform/inc", SDK / "source",
                SDK / "source/third_party/CMSIS/Core/Include"]
    sources = [ROOT / "main.c", BUILD / "ti_msp_dl_config.c",
               SDK / "source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c"]
    sources += sorted((ROOT / "user_driver").glob("*.c"))
    sources += sorted((ROOT / "vl53l0x").rglob("*.c"))
    objects = []
    for i, source in enumerate(sources):
        obj = BUILD / f"source_{i:03d}.o"
        print(f"Compiling {source.name}")
        run([COMPILER / "bin/tiarmclang.exe", *flags, "-gdwarf-3", "-Wall",
             *[f"-I{p.as_posix()}" for p in includes], "-c", source, "-o", obj])
        objects.append(obj)
    run([COMPILER / "bin/tiarmclang.exe", *flags, *objects,
         f"-Wl,-i{(SDK / 'source').as_posix()}",
         f"-Wl,-i{(COMPILER / 'lib').as_posix()}", "-Wl,--rom_model",
         "-Wl,-m,balance_control.map", "-Wl,-ldevice.cmd.genlibs",
         "-Wl,-llibc.a", "-Wl,-ldevice_linker.cmd", "-o", "balance_control.out"])
    run([COMPILER / "bin/tiarmobjcopy.exe", "-O", "ihex",
         "balance_control.out", "balance_control.hex"])
print(f"HEX: {BUILD / 'balance_control.hex'}")
