"""Select the installed ESP32 Xtensa configuration for this ESP-IDF project."""
import os
from pathlib import Path
import shutil


def action_extensions(base_actions, project_path):
    # Respect an explicitly configured toolchain. Some Windows installations
    # expose the generic assembler without selecting its ESP32 instruction set.
    if not os.environ.get("XTENSA_GNU_CONFIG"):
        compiler = shutil.which("xtensa-esp32-elf-gcc")
        if compiler:
            config = Path(compiler).resolve().parent.parent / "lib" / "xtensa_esp32.so"
            if config.is_file():
                os.environ["XTENSA_GNU_CONFIG"] = str(config)
                # The matching multilib must also be selected for the linker,
                # including the separately configured bootloader project.
                flag = "-mdynconfig=xtensa_esp32.so"
                for name in ("CFLAGS", "CXXFLAGS", "ASMFLAGS", "LDFLAGS"):
                    current = os.environ.get(name, "")
                    if flag not in current.split():
                        os.environ[name] = (current + " " + flag).strip()
    return {}
