# SPDX-License-Identifier: GPL-2.0-or-later
"""Package a clean Release install or test its ZIP on a fresh native runner."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile
import zipfile


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest() + "  " + path.name + "\n"


def inspect(root, arch):
    exe = root / "BlendPhys.exe"
    with exe.open("rb") as f:
        f.seek(60)
        f.seek(int.from_bytes(f.read(4), "little"))
        if f.read(6) != b"PE\0\0" + {"x64": b"\x64\x86", "arm64": b"\x64\xaa"}[arch]:
            raise RuntimeError("Incorrect executable architecture")
    for item in ("blender-launcher.exe", "5.3/python", "5.3/scripts", "blender.shared",
                 "license/others/TetGen.txt", "portable", "README.txt"):
        if not (root / item).exists():
            raise FileNotFoundError(item)
    for script in root.glob("*.cmd"):
        if b"blender.exe" in script.read_bytes().lower():
            raise RuntimeError(f"Incorrect launcher path in {script}")
    lib = root / "5.3/scripts/addons_core/cycles/lib"
    required = ["kernel_optix.ptx.zst", "kernel_optix_mnee.ptx.zst",
                "kernel_optix_shader_raytrace.ptx.zst", "kernel_compute_75.ptx.zst"]
    for sm in ([121] if arch == "arm64" else [50, 52, 60, 70, 75, 86, 120]):
        required.append(f"kernel_sm_{sm}.cubin.zst")
    if arch == "x64":
        for gfx in "1010 1011 1012 1030 1031 1032 1034 1035 1036 1100 1101 1102 1103 1150 1151 1152 1153 1200 1201".split():
            required.extend([f"kernel_gfx{gfx}.fatbin.zst", f"kernel_rt_gfx{gfx}.hipfb.zst"])
        if not any(root.rglob("cycles_kernel_oneapi_aot.dll")):
            raise FileNotFoundError("oneAPI AOT kernels")
    for name in required:
        if (lib / name).stat().st_size < 1024:
            raise RuntimeError("Invalid kernel " + name)


def package(root, arch, version, archive):
    sha = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    (root / "portable").mkdir(exist_ok=True)
    (root / "README.txt").write_text(
        f"BlendPhys {version} for Windows {arch} (prerelease)\n\n"
        "Extract the entire folder to a writable location and run BlendPhys.exe.\n"
        "Keep the portable folder to store preferences here. No SDK installation is required.\n"
        "GPU acceleration requires compatible hardware and drivers. CPU mode is available.\n"
        "Use copies of your files. Standard Blender can discard BlendPhys features.\n"
        "Unofficial Blender fork. See the included license directory.\n"
        f"Source and build scripts https://github.com/gurralol/BlendPhys/tree/{sha}\n",
        encoding="utf-8")
    inspect(root, arch)
    archive.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(archive, "x", zipfile.ZIP_DEFLATED, compresslevel=5) as z:
        for path in sorted(root.rglob("*")):
            if path.suffix.lower() not in {".pdb", ".ilk", ".exp", ".lib", ".obj", ".pyc"}:
                z.write(path, Path(archive.stem) / path.relative_to(root))
    archive.with_suffix(".zip.sha256").write_text(digest(archive), encoding="ascii", newline="\n")


def test(archive, arch):
    if digest(archive) != archive.with_suffix(".zip.sha256").read_text(encoding="ascii"):
        raise RuntimeError("ZIP checksum mismatch")
    with tempfile.TemporaryDirectory(prefix="BlendPhys test ") as temp:
        with zipfile.ZipFile(archive) as z:
            z.extractall(temp)
        root = Path(temp) / archive.stem
        inspect(root, arch)
        env = dict(os.environ, CUDA_VISIBLE_DEVICES="-1", PATH=r"C:\Windows\System32;C:\Windows")
        for key in list(env):
            if key.startswith(("CUDA_PATH", "BLENDER_", "PYTHON", "HIP_PATH")):
                del env[key]
        for script, args, marker in [
            (Path(__file__).with_name("smoke.py"), [], "BlendPhys portable smoke passed"),
            (Path("tests/python/modeling/modifiers/physics_device_auto.py"), ["--", "CPU"], "Automatic replay CPU"),
        ]:
            result = subprocess.run([root / "BlendPhys.exe", "-b", "--factory-startup", "-noaudio",
                                     "--python-exit-code", "1", "--python", script.resolve(), *args],
                                    env=env, cwd=temp, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, errors="replace", timeout=600)
            print(result.stdout)
            result.check_returncode()
            if marker not in result.stdout:
                raise RuntimeError("Missing completion message from " + script.name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["pack", "test"])
    parser.add_argument("arch", choices=["x64", "arm64"])
    parser.add_argument("version")
    parser.add_argument("work", type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r"5\.3\.1-beta\.[1-9][0-9]*", args.version):
        parser.error("Expected 5.3.1-beta.N")
    archive = args.work / "dist" / f"BlendPhys-{args.version}-windows-{args.arch}.zip"
    if args.mode == "pack":
        package(args.work / "install", args.arch, args.version, archive)
    else:
        test(archive, args.arch)
