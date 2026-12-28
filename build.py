from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import subprocess as sp
import os, sys, json, shutil
os.chdir(Path(__file__).resolve().parent)
v = Path("vendor/autoas/infras")
cc = os.environ.get("ARM_CC") or shutil.which("arm-none-eabi-gcc")
if not cc:
    cc = str(next(Path("../tools").glob("*/bin/arm-none-eabi-gcc"), "arm-none-eabi-gcc"))
rt = Path("vendor/freertos")
lw = Path("vendor/lwip")
mb = Path("vendor/mbedtls")
modules = [p for group in ("communication","diagnostic","memory","mcal","crypto")
           for p in sorted((v/group).iterdir()) if p.is_dir()]
support = [v/"system/EcuM",v/"system/EcuM/config",v/"system/timer",
           *[v/"libraries"/m for m in ("factory","mempool","crc","stdbit")]]
includes = [Path("src"),Path("config/GEN"),Path("config"),v/"include", *modules,*support,
            (Path("vendor/stm32-mcal") if Path("vendor/stm32-mcal").exists() else Path("../STM32F4_MCAL")) / "modules/CAN/include",mb/"include",mb/"library",
            lw/"src/include",lw/"contrib/ports/freertos/include",rt/"include",
            rt/"portable/GCC/ARM_CM4F"]
defs = ["USE_"+p.name.upper() for p in modules] + ["USE_MCU","USE_MBEDTLS","USE_MBEDTLS_V3","USE_LWIP",
        'MBEDTLS_USER_CONFIG_FILE="mbed_port.h"',"FLS_BANK0_ADDRESS=0x60000000u","FLS_BANK0_SIZE=4096","FLS_BANK1_SIZE=4096"]
flags = ["-mcpu=cortex-m4","-mthumb","-mfpu=fpv4-sp-d16","-mfloat-abi=softfp","-Os","-g","-flto",
         "-ffunction-sections","-fdata-sections",*["-I"+str(p) for p in includes],
         *["-D"+s for s in defs]]
sources = [s for p in modules+support+[Path("src"),Path("config/GEN")] for s in p.glob("*.c")
           if s.name != "Xcp_DspPgm.c" and not s.name.endswith("_Test.c") and s!=v/"mcal/Can/Can.c"]
sources += list((v/"libraries/crc/src").glob("*.c"))
sources += list(mb.glob("library/*.c"))
sources += [p for glob in ("src/core/*.c","src/core/ipv4/*.c","src/api/*.c","src/netif/ethernet.c",
                           "contrib/ports/freertos/sys_arch.c") for p in lw.glob(glob)]
sources += [rt/n for n in ("tasks.c","queue.c","list.c","portable/GCC/ARM_CM4F/port.c","portable/MemMang/heap_4.c")]
out=Path("build/full")
out.mkdir(parents=True,exist_ok=True)
database = [{"directory": str(Path.cwd()), "file": str(p),
             "arguments": [cc, *flags, "-c", str(p)]}
            for p in sources if p.parent == Path("src")]
Path("build/application-commands.json").write_text(json.dumps(database, indent=2))
if sys.argv[1:] == ["--analysis-config"]:
    sys.exit(0)

def compile_one(p):
    obj=out/("_".join(p.with_suffix("").parts)+".o")
    r=sp.run([cc,*flags,"-c",str(p),"-o",str(obj)],capture_output=True,text=True)
    if r.returncode: print(r.stderr,file=sys.stderr)
    return obj if not r.returncode else None
with ThreadPoolExecutor(max_workers=10) as pool:
    objs=list(pool.map(compile_one,sources))
if None in objs: sys.exit(1)
sp.run([cc,*flags,"-nostartfiles","--specs=nano.specs","--specs=nosys.specs","-Tstm32.ld",
        "-Wl,--gc-sections,-Map=build/ecu.map",*map(str,objs),"-o","build/reverse.elf"],check=True)
