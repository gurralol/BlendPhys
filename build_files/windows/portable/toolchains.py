# SPDX-License-Identifier: GPL-2.0-or-later
"""Fetch only build-time SDK components into an isolated runner directory."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

NVIDIA = "https://developer.download.nvidia.com/compute/cuda/redist/"
MANIFESTS = {
    "12.9.1": "8335301010b0023ee1ff61eb11e2600ca62002d76780de4089011ad77e0c7630",
    "13.4.1": "e24677584a7161a69f370271fc638b252a0e77e48bdf5fccf1862bae028c08d5",
}


def fetch(url, digest, path):
    print("Downloading", url, flush=True)
    subprocess.run(["curl.exe", "--fail", "--location", "--retry", "4", "--output", path, url], check=True)
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
            raise RuntimeError(f"Unexpected digest for {url}")


def extract(url, digest, dest, strip=False):
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        archive = Path(tmp) / "sdk.zip"
        fetch(url, digest, archive)
        with zipfile.ZipFile(archive) as z:
            z.extractall(Path(tmp) / "contents")
        root = Path(tmp) / "contents"
        if strip:
            root, = root.iterdir()
        shutil.copytree(root, dest, dirs_exist_ok=True)


def cuda(root, version, system):
    dest = root / "CUDA" / ("v" + version.rsplit(".", 1)[0])
    dest.parent.mkdir(exist_ok=True)
    manifest = root / f"redistrib_{version}.json"
    fetch(NVIDIA + manifest.name, MANIFESTS[version], manifest)
    packages = json.loads(manifest.read_bytes())
    components = ["cuda_nvcc", "cuda_cudart"]
    components += ["cuda_cccl"] if version.startswith("12.") else ["cccl", "cuda_crt", "libnvvm"]
    for key in components:
        info = packages[key][system]
        extract(NVIDIA + info["relative_path"], info["sha256"], dest, strip=True)
    subprocess.run([dest / "bin/nvcc.exe", "--version"], check=True)


def headers(root, repo, commit, name):
    dest = root / name
    env = dict(os.environ, GIT_LFS_SKIP_SMUDGE="1")
    for args in (["init", "-q"], ["sparse-checkout", "set", "include"],
                 ["remote", "add", "origin", f"https://github.com/NVIDIA/{repo}.git"],
                 ["config", "remote.origin.promisor", "true"],
                 ["config", "remote.origin.partialclonefilter", "blob:none"],
                 ["fetch", "--depth=1", "--filter=blob:none", "origin", commit],
                 ["checkout", "--detach", commit]):
        dest.mkdir(exist_ok=True)
        subprocess.run(["git", "-C", dest, *args], env=env, check=True)


def prepare(root, arch):
    root.mkdir(parents=True, exist_ok=True)
    headers(root, "optix-dev", "fff65c2a7c592f1ea5f1661ad7d2381cf965f9bd", "OptiX SDK 9.0.0")
    headers(root, "DLSS", "374959484e79a640feaba44c93ac8cfb0a03f5b5", "DLSS SDK 310.9.1")
    cuda(root, "13.4.1", "windows-arm64" if arch == "arm64" else "windows-x86_64")
    if arch == "arm64":
        return
    cuda(root, "12.9.1", "windows-x86_64")
    extract("https://registrationcenter-download.intel.com/akdlm/IRC_NAS/c3528524-71ec-4ef5-9622-f0fc3b205951/w_ocloc_p_2025.3.7.zip",
            "dacbba2842d547b21990a98fa4cb6a52d46238d349b2075b01f5e361728fe627", root / "intel")
    ocloc, = (root / "intel").rglob("ocloc.exe")
    shutil.copytree(ocloc.parent, root / "ocloc_101.8424")
    extract("https://repo.radeon.com/rocm/windows/rocm-rel-7.1.1/rocm_sdk_core-0.1.dev0-py3-none-win_amd64.whl",
            "95342b638ad4cd992e4c5e732b24878530113a4dee28f8376a214a2d26d67f95", root / "amd")
    hip = root / "hip_sdk_7.1.52802"
    (root / "amd/_rocm_sdk_core").rename(hip)
    subprocess.run([hip / "bin/hipcc.exe", "--version"], env=dict(os.environ, HIP_PATH=str(hip)), check=True)
