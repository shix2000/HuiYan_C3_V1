"""Work around Espressif assembler wrapper path errors on Windows for ESP32-C3."""
Import("env")

import os
import shutil
import subprocess
from pathlib import Path

if os.name == "nt" and env.BoardConfig().get("build.mcu") == "esp32c3":
    toolchain = Path(env.PioPlatform().get_package_dir("toolchain-riscv32-esp"))
    tools = toolchain / "riscv32-esp-elf" / "bin"
    probe = subprocess.run(
        [str(tools / "as.exe"), "--version"],
        capture_output=True, text=True, errors="replace", timeout=15,
    )
    if probe.returncode and "Failed to get path name" in (probe.stdout + probe.stderr):
        # ESP32-C3 uses the baseline RV32IMC ISA, supported by this bundled assembler.
        # Keep the installed toolchain intact; GCC's -B changes only tool lookup.
        assembler = tools / "as-xespv2p1.exe"
        if not assembler.is_file():
            raise RuntimeError("Bundled ESP32-C3 assembler not found: " + str(assembler))
        local_tools = Path(env.subst("$BUILD_DIR")) / "assembler"
        local_tools.mkdir(parents=True, exist_ok=True)
        target = local_tools / "as.exe"
        if not target.exists() or target.read_bytes() != assembler.read_bytes():
            shutil.copy2(assembler, target)
        prefix = "-B" + local_tools.as_posix() + "/"
        env.Append(CCFLAGS=[prefix])
        print("ESP32-C3: using bundled assembler directly (Windows wrapper path error)")
