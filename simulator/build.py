"""
Compile firmware/core + the sim bridge into simulator/build/robot_core.{dll,so,dylib}.

Uses g++/clang++ if available, otherwise MSVC (found via vswhere) on Windows.
Built with -fno-exceptions -fno-rtti to match the embedded build.
"""

import os
import platform
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CORE_DIR = ROOT / "firmware" / "core"
SIM_DIR = ROOT / "firmware" / "sim"
BUILD_DIR = Path(__file__).resolve().parent / "build"

SOURCES = sorted(CORE_DIR.glob("*.cpp")) + [SIM_DIR / "sim_bridge.cpp"]
HEADERS = sorted(CORE_DIR.glob("*.h"))


def library_path() -> Path:
    system = platform.system()
    ext = {"Windows": ".dll", "Darwin": ".dylib"}.get(system, ".so")
    return BUILD_DIR / f"robot_core{ext}"


def needs_rebuild() -> bool:
    lib = library_path()
    if not lib.exists():
        return True
    lib_time = lib.stat().st_mtime
    return any(src.stat().st_mtime > lib_time for src in SOURCES + HEADERS)


def build_with_gcc_like(compiler: str) -> None:
    cmd = [
        compiler,
        "-std=c++17", "-O2", "-shared", "-fPIC",
        "-fno-exceptions", "-fno-rtti",
        "-Wall", "-Wextra", "-Wpedantic",
        "-o", str(library_path()),
        *[str(s) for s in SOURCES],
    ]
    if platform.system() == "Windows":
        cmd.insert(1, "-static")  # avoid needing MinGW runtime DLLs on PATH
    print(" ".join(cmd))
    subprocess.run(cmd, check=True)


def find_msvc_vcvars() -> Path | None:
    vswhere = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / \
        "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
    if not vswhere.exists():
        return None
    result = subprocess.run(
        [str(vswhere), "-all", "-products", "*", "-property", "installationPath"],
        capture_output=True, text=True,
    )
    # DLL must match Python's bitness.
    bits = struct.calcsize("P") * 8
    bat = "vcvars64.bat" if bits == 64 else "vcvars32.bat"
    for install in result.stdout.strip().splitlines():
        path = Path(install) / "VC" / "Auxiliary" / "Build" / bat
        if path.exists():
            return path
    return None


def build_with_msvc(vcvars: Path) -> None:
    sources = " ".join(f'"{s}"' for s in SOURCES)
    cl_cmd = (
        "cl /nologo /std:c++17 /O2 /LD /W4 "
        "/EHs-c- /GR- /D_HAS_EXCEPTIONS=0 "
        f'/Fo"{BUILD_DIR}\\\\" /Fe"{library_path()}" {sources}'
    )
    # vcvars only affects its own shell, so run both in one batch file.
    bat = BUILD_DIR / "_build_msvc.bat"
    bat.write_text(f'@echo off\r\ncall "{vcvars}" >nul 2>nul\r\n{cl_cmd}\r\n')
    print(cl_cmd)
    subprocess.run(["cmd", "/c", str(bat)], check=True)


def build() -> Path:
    BUILD_DIR.mkdir(exist_ok=True)

    for compiler in ("g++", "clang++"):
        if shutil.which(compiler):
            build_with_gcc_like(compiler)
            break
    else:
        vcvars = find_msvc_vcvars() if platform.system() == "Windows" else None
        if vcvars is None:
            sys.exit(
                "No C++ compiler found. Install one of:\n"
                "  Windows: Visual Studio Build Tools (C++ workload) or MinGW-w64\n"
                "  Linux:   sudo apt install g++\n"
                "  macOS:   xcode-select --install"
            )
        build_with_msvc(vcvars)

    print(f"Built {library_path()}")
    return library_path()


if __name__ == "__main__":
    build()
