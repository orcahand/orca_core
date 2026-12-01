"""Build the two motor images from the prepared local source archive, offline."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import zipfile

from check_images import verify_image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUTPUT = ROOT / "build/ti-ram"
SOURCE = ROOT / "build/ti-bringup/firmware-sources.zip"
SOURCE_HASH = "0a50a9bc37c1a74c4e9c61ec6f84478ab6f6cd7ed79a665af97adc0b77d52b76"


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Source differs from expected version at {old!r}")
    return text.replace(old, new)


def prepare_cpu1(root):
    main = root / "sys_main.c"
    code = main.read_text()
    code = replace_once(code, "volatile SYSTEM_Vars_t systemVars;", """
// The debugger releases this gate only after verifying both RAM images.
volatile uint16_t ramDebugStage;
volatile SYSTEM_Vars_t systemVars;""")
    code = replace_once(code, "    Device_init();", """
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS3, MEMCFG_GSRAMCONTROLLER_CPU2);
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS4, MEMCFG_GSRAMCONTROLLER_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D5RAM, SYSCTL_CPUSEL_CPU2);
    ramDebugStage = 1U;
    while (ramDebugStage != 2U) {}
    Device_init();""")
    code = replace_once(code, "    Device_bootCPU2(BOOT_MODE_CPU2);",
                        "    Device_bootCPU2(BOOTMODE_BOOT_TO_M0RAM);\n    ramDebugStage = 3U;")
    code = replace_once(code, "    SysCtl_allocateFlashBank(SYSCTL_FLASH_BANK4, SYSCTL_CPUSEL_CPU2);", "")
    main.write_text(code)
    board = root / "tida-010992_E1/syscfg/board.c"
    code = replace_once(board.read_text(), "SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU1",
                        "SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU2")
    code, count = re.subn(r"(?m)^\s*SysCtl_allocateFlashBank\([^;]+;", "", code)
    if count != 5:
        raise ValueError("Unexpected board flash bank setup")
    board.write_text(code)


def compile_core(core, compiler_root):
    root = OUTPUT / "work" / core
    project = root / "tida-010992_E1"
    generated = project / "syscfg"
    dest = OUTPUT / core
    dest.mkdir(parents=True, exist_ok=True)
    compiler = compiler_root / "bin/cl2000.exe"
    includes = [root, generated, compiler_root / "include"]
    for path in re.findall(r'--include_path="([^"]+)"', (project / "ccsIncludes.opt").read_text()):
        marker = "/firmware/" + core + "/"
        if marker in path:
            includes.append(root / path.split(marker, 1)[1])

    rules = (project / "subdir_rules.mk").read_text()
    defines = re.findall(r"--define=(\w+)", rules)
    defines.remove("_FLASH")
    flags = ["-v28", "-ml", "-mt", "--cla_support=cla2", "--float_support=fpu64",
             "--tmu_support=tmu1", "--vcu_support=vcrc", "-O2", "--opt_for_speed=3",
             "--fp_mode=relaxed", "--abi=eabi", "--symdebug:dwarf", "--gen_func_subsections=on"]
    flags.extend("--define=" + name for name in defines)
    flags.extend("--include_path=" + str(p) for p in dict.fromkeys(includes))
    inputs = re.findall(r'"\./([^"]+\.obj)"', (project / "ccsObjs.opt").read_text())
    sources = [root / Path(obj).with_suffix(".c") for obj in inputs if not obj.startswith("syscfg/")]
    sources.extend(sorted(generated.glob("*.c")))
    objects = []
    with (dest / "build.log").open("w") as log:
        for source in sources:
            if not source.exists():
                source = source.with_suffix(".asm")
            objdir = dest / "obj" / source.parent.relative_to(root)
            objdir.mkdir(parents=True, exist_ok=True)
            subprocess.run([compiler, *flags, "--compile_only", "--obj_directory=" + str(objdir), source],
                           cwd=dest, stdout=log, stderr=subprocess.STDOUT, check=True)
            objects.append(objdir / source.with_suffix(".obj").name)
        image = dest / (core + "-ram.out")
        subprocess.run([compiler, *flags, "-z", "--define=" + core.upper(),
                        "--rom_model", "--stack_size=0x100", "--entry_point=code_start",
                        "--warn_sections", "--diag_error=10247", "--map_file=" + str(image.with_suffix(".map")),
                        "-o", image, *objects, root / "src_device/driverlib.lib", HERE / "motor_ram.cmd",
                        "--search_path=" + str(compiler_root / "lib"), "-llibc.a"],
                       cwd=dest, stdout=log, stderr=subprocess.STDOUT, check=True)
    return verify_image(image, core)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", type=Path, default=Path(
        "C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS"))
    args = parser.parse_args()
    if hashlib.sha256(SOURCE.read_bytes()).hexdigest() != SOURCE_HASH:
        raise ValueError("The motor source archive differs from the reviewed version")
    with zipfile.ZipFile(SOURCE) as archive:
        archive.extractall(OUTPUT / "work")
    prepare_cpu1(OUTPUT / "work/cpu1")
    images = {core: compile_core(core, args.compiler) for core in ("cpu1", "cpu2")}
    manifest = {"source_sha256": SOURCE_HASH, "images": images}
    (OUTPUT / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(images, indent=2))


if __name__ == "__main__":
    main()
