# SPDX-License-Identifier: GPL-2.0-or-later
"""Run in the native Visual Studio developer prompt from the repository root."""
import argparse
import os
from pathlib import Path
import re
import subprocess

from toolchains import prepare


def run(*args):
    print(*args, flush=True)
    subprocess.run(args, check=True)


def check_options(build, arch):
    # Some SDK probes disable options only in the Cycles directory scope.
    # Check actual compiler definitions in addition to the top-level cache.
    required = ["CYCLES", "PYTHON_INSTALL", "WINDOWS_BUNDLE_CRT", "XPBD_CUDA",
                "CYCLES_DEVICE_CUDA", "CYCLES_CUDA_BINARIES", "CYCLES_DEVICE_OPTIX", "DLSS"]
    flags = ["XPBD_CUDA", "CUDA", "OPTIX", "DLSS"]
    if arch == "x64":
        required += ["CYCLES_DEVICE_HIP", "CYCLES_DEVICE_HIPRT", "CYCLES_HIP_BINARIES",
                     "CYCLES_DEVICE_ONEAPI", "CYCLES_ONEAPI_BINARIES"]
        flags += ["HIP", "HIPRT", "ONEAPI", "XPBD_CUDA_LEGACY"]
    cache = (build / "CMakeCache.txt").read_text(encoding="utf-8")
    defines = set()
    with (build / "build.ninja").open(encoding="utf-8") as f:
        for line in f:
            if "DEFINES =" in line:
                defines.update(re.findall(r"[-/]DWITH_(\w+)", line))
    missing = [key for key in required if not re.search(
        rf"^WITH_{key}:\w+=(ON|TRUE|1)$", cache, re.M)]
    missing.extend(set(flags) - defines)
    if missing:
        raise RuntimeError(f"Missing release features: {missing}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("arch", choices=("x64", "arm64"))
    parser.add_argument("work", type=Path)
    parser.add_argument("--prepared", action="store_true", help="Reuse a provisioned SDK directory")
    args = parser.parse_args()
    arch = args.arch
    if os.environ.get("VSCMD_ARG_TGT_ARCH") != arch or os.environ["PROCESSOR_ARCHITECTURE"] != (
            "AMD64" if arch == "x64" else "ARM64"):
        raise RuntimeError("Run from a native Visual Studio developer prompt for " + arch)
    work = args.work.resolve()
    sdk = work / "sdk"
    build = work / "build"
    if not args.prepared:
        prepare(sdk, arch)
    opts = [f"-DBUILDBOT_{key}_TOOLKITS_ROOT_DIR:PATH={sdk.as_posix()}"
            for key in ("CUDA", "OPTIX", "DLSS", "HIP", "OCLOC")]
    cuda = sdk / "CUDA/v13.4"
    opts += [f"-DCUDAToolkit_ROOT:PATH={cuda.as_posix()}",
             f"-DCUDAToolkit_NVCC_EXECUTABLE:FILEPATH={cuda.as_posix()}/bin/nvcc.exe"]
    if arch == "x64":
        opts += [f"-DHIP_ROOT_DIR:PATH={sdk.as_posix()}/hip_sdk_7.1.52802",
                 "-DXPBD_CUDA_ARCHS:STRING=75;80;86;89;90;100;120",
                 "-DXPBD_CUDA12_ARCHS:STRING=50;52;60;61;70;75;80;86;89"]
    else:
        opts += ["-DXPBD_CUDA_ARCHS:STRING=75;121"]
    run("cmake", "-S", ".", "-B", build, "-G", "Ninja", *opts,
        "-C", "build_files/buildbot/config/blender_windows.cmake",
        "-DCMAKE_BUILD_TYPE=Release", "-DWITH_XPBD_CUDA=ON",
        "-DWITH_WINDOWS_BUNDLE_CRT=ON", "-DWITH_WINDOWS_RELEASE_PDB=OFF",
        "-DWITH_WINDOWS_RELEASE_STRIPPED_PDB=OFF", "-DWITH_CYCLES_CUDA_BUILD_SERIAL=ON",
        "-DHIPRT_COMPILER_PARALLEL_JOBS=2", "-DSYCL_OFFLINE_COMPILER_PARALLEL_JOBS=2",
        f"-DCMAKE_INSTALL_PREFIX={work.as_posix()}/install")
    check_options(build, arch)
    run("cmake", "--build", build, "--target", "install", "--parallel", "4")


if __name__ == "__main__":
    main()
