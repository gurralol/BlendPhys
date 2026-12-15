# Cycles CUDA plan

## Goal

Render with Cycles on this machine's GPU. It's an NVIDIA GTX 1070: Pascal, compute capability
6.1, driver 581.57. Build the CUDA kernel for `sm_61` only, into the existing
`build_windows_x64_vc18_Release`. No Blender source changes.

**Why CUDA is missing now:** the build was configured with `WITH_CYCLES_CUDA_BINARIES=OFF`,
which is the default outside `make release`. So the install has no
`5.2/scripts/addons_core/cycles/lib` folder, and no CUDA toolkit is installed either. At
startup Cycles offers CUDA only when it finds precompiled kernels or `nvcc`
(`intern/cycles/device/cuda/device.cpp:39`).

**Not the goal:** OptiX. Its SDK isn't found, so it's compiled out, and a 1070 has no RT cores
for it to use.

## Known constraints

- **The toolkit must be CUDA 12.x.** CUDA 13 dropped Maxwell, Pascal and Volta. With 13,
  Blender's CMake skips `sm_5x`/`sm_6x` and only prints a status line
  (`intern/cycles/kernel/device/cuda/CMakeLists.txt:173`). Use **12.9.x**: from 12.9 on, a
  build for at most two architectures gets `--split-compile=0`, which speeds it up (same file,
  line 62).
- **CUDA 12.9 can't use VS 2026's toolset (verified 2026-11-26).** This build uses Visual
  Studio 2026, MSVC 19.51 (toolset 14.51.36231). CUDA 12.9's `host_config.h` rejects
  `_MSC_VER >= 1950`. `-allow-unsupported-compiler` doesn't help, because the 14.51 STL then
  refuses CUDA older than 13.2 (`STL1002`). Its `static_assert(false, ...)` in
  `<type_traits>` and `<utility>` also fails under nvcc 12.9, even for an empty kernel, since
  nvcc always includes those headers. CUDA 12.9.1 officially supports only up to MSVC 193x
  / VS 2022
  ([12.9.1 install guide](https://docs.nvidia.com/cuda/archive/12.9.1/cuda-installation-guide-microsoft-windows/index.html)).
- **What works:** the VS 2022 toolset, MSVC 14.44.35207, installed alongside in VS 2026.
  Pointing nvcc at its `cl.exe` isn't enough on its own. MSBuild sets `INCLUDE` to the
  project toolset's (14.51) headers for custom build steps
  (`SetBuildDefaultEnvironmentVariables` in `MSBuild/Microsoft/VC/v180/Microsoft.Cpp.Current.targets`),
  and nvcc doesn't rerun vcvars. So `CUDA_NVCC_FLAGS` also passes `-Xcompiler /X`, which
  makes `cl` ignore `INCLUDE`, plus `-isystem` for the 14.44 `include` and the Windows SDK
  `ucrt` folders. See 2.1.
- Blender passes `CUDA_HOST_COMPILER` to nvcc as `-ccbin` when it's set, and passes
  `CUDA_NVCC_FLAGS` through
  (`intern/cycles/kernel/device/cuda/CMakeLists.txt:37`, `:134`).
- **These paths contain version numbers** (`14.44.35207`, SDK `10.0.26100.0`). If a Visual
  Studio or Windows SDK update changes them, the kernel build fails until 2.1 is rerun with
  the new paths.

## Working rules

- Run commands in PowerShell from the workspace root, `C:\Users\Gustav\Projects\BlendPhys`.
- **Keep driver 581.57.** Don't let the CUDA installer replace it with its older bundled
  driver.
- **Never build ALL_BUILD or INSTALL**, since INSTALL depends on ALL_BUILD. Build
  `cycles_kernel_cuda` and copy its output into the install by hand (step 2.3).
- Tick each step's box as it passes. This plan changes no source, so the only commit is this
  file at the end (4.1).

## Rebuild costs

| Change | Rebuild |
| --- | --- |
| CMake reconfigure (2.1) | 1.7 min (measured) |
| First `sm_61` kernel build (2.2) | 3.1 min (measured; `--split-compile=0` on 4 cores) |
| Edit under `intern/cycles/kernel/` | A targeted build with `BuildProjectReferences=false` (the usual workflow) does **not** rebuild the cubin. Rerun 2.2 (~3 min) and 2.3, or the installed kernel goes stale. A build with project references does rebuild it, since `cycles_kernel` depends on `cycles_kernel_cuda`, but the copy in 2.3 is still needed. |
| Anything else (modifiers, physics, draw) | no kernel rebuild; the cubin's custom command is up to date |

## Phase 1: Toolkit

- [x] **1.1 Install CUDA Toolkit 12.9.x.** Use NVIDIA's CUDA Toolkit archive: Windows,
  x86_64, exe (local). Pick *Custom* install. Under *CUDA*, keep *Development* and *Runtime*.
  Untick *Visual Studio Integration*, *Nsight* and *Driver components*. Don't install CUDA 13
  alongside it.
  *Done when:* in a **new** PowerShell window, `$env:CUDA_PATH` ends in `v12.9` and
  `nvcc --version` reports release 12.9.
  *Result:* installed 12.9.1 (nvcc 12.9.86) with the signed network installer, run elevated:
  `cuda_12.9.1_windows_network.exe -s nvcc_12.9 cudart_12.9 thrust_12.9 -n`. That took
  about 1 min, and the driver stayed at 581.57.

- [x] **1.2 Read the MSVC bound.** *Result:* `#if _MSC_VER < 1910 || _MSC_VER >= 1950`, so
  19.51 is outside it.

  ```powershell
  Select-String -Path "$env:CUDA_PATH\include\crt\host_config.h" -Pattern '_MSC_VER'
  ```

  *Done when:* the upper bound is noted here. If it is `>= 1950` or lower, MSVC 19.51 falls
  outside it, and 1.3 needs the fallback flag.

- [x] **1.3 Smoke-test nvcc with VS 2026.** *Result:* fails both ways; see *Known
  constraints*. Open a developer shell, then compile a tiny kernel:

  ```powershell
  & "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64 -HostArch amd64
  ```

  ```powershell
  New-Item -ItemType Directory -Force "$env:TEMP\nvcc_test" | Out-Null; Set-Location "$env:TEMP\nvcc_test"
  ```

  ```powershell
  Set-Content -Encoding ascii test.cu '#include <cstdint>', '__global__ void k(uint32_t *p) { p[threadIdx.x] = threadIdx.x; }'
  ```

  ```powershell
  nvcc -arch=sm_61 --cubin -std=c++17 -Wno-deprecated-gpu-targets test.cu -o test.cubin
  ```

  - If it passes, no extra flag is needed.
  - If it fails with *unsupported Microsoft Visual Studio version*, rerun with
    `-allow-unsupported-compiler`. If that passes, use the flag in 2.1.
  - If `cudafe++` dies or it still fails, do 1.4.

  *Done when:* `test.cubin` exists and the flag it needed, if any, is noted here.

- [x] **1.4 (Only if 1.3 fails) Add the VS 2022 toolset.**
  *Result:* added component `Microsoft.VisualStudio.Component.VC.14.44.17.14.x86.x64` (MSVC
  14.44.35207) in about 4 min:
  `setup.exe modify --installPath "C:\Program Files\Microsoft Visual Studio\18\Community" --add <id> --passive --norestart`,
  run elevated. `Launch-VsDevShell.ps1` in this VS has no `-VsDevCmdArguments` parameter,
  so the test ran from a default (14.51) developer shell, which matches the MSBuild
  environment. `-ccbin <14.44 cl.exe>` alone still picked up the 14.51 headers. Adding
  `-Xcompiler /X -isystem <14.44>\include -isystem <SDK>\ucrt` compiled the test kernel with
  no `-allow-unsupported-compiler`.

## Phase 2: Build the kernel

- [x] **2.1 Reconfigure.** This is the command that worked. It passes the toolkit path
  explicitly, because a shell started before the CUDA install doesn't have `CUDA_PATH`:

  ```powershell
  cmake -S blender -B build_windows_x64_vc18_Release -DWITH_CYCLES_CUDA_BINARIES=ON -DCYCLES_CUDA_BINARIES_ARCH=sm_61 "-DCUDA_TOOLKIT_ROOT_DIR=C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.9" "-DCUDA_HOST_COMPILER=C:/Program Files/Microsoft Visual Studio/18/Community/VC/Tools/MSVC/14.44.35207/bin/Hostx64/x64/cl.exe" "-DCUDA_NVCC_FLAGS=-Xcompiler;/X;-isystem;C:/Program Files/Microsoft Visual Studio/18/Community/VC/Tools/MSVC/14.44.35207/include;-isystem;C:/Program Files (x86)/Windows Kits/10/include/10.0.26100.0/ucrt"
  ```

  *Result:* CUDA 12.9 found, no skip message, and the generated nvcc command has `-arch=sm_61`,
  the 14.44 `-ccbin` and `--split-compile=0`.

  *Done when:* configure doesn't warn that the CUDA compiler wasn't found, and prints no
  `sm_61 ... skipped` line. `CMakeCache.txt` should have `WITH_CYCLES_CUDA_BINARIES:BOOL=ON`
  and a `CUDA_NVCC_EXECUTABLE` under `v12.9`.

- [x] **2.2 Build only the kernel, timed.** *Result:* 3.1 min. The `.cubin` is 15.9 MB and
  the `.zst` is 3.7 MB. This was the command used; it builds only this project:

  ```powershell
  & "C:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe" build_windows_x64_vc18_Release\intern\cycles\kernel\device\cuda\cycles_kernel_cuda.vcxproj -p:Configuration=Release -p:Platform=x64 -p:BuildProjectReferences=false -nologo -v:minimal
  ```

  *Done when:*
  `build_windows_x64_vc18_Release\intern\cycles\kernel\device\cuda\kernel_sm_61.cubin.zst`
  exists. If it's somewhere else, find it with
  `Get-ChildItem -Recurse -Filter 'kernel_sm_61*' build_windows_x64_vc18_Release\intern\cycles`.
  Write the time into *Rebuild costs*.

- [x] **2.3 Install the kernel by hand.**

  ```powershell
  New-Item -ItemType Directory -Force build_windows_x64_vc18_Release\bin\Release\5.2\scripts\addons_core\cycles\lib | Out-Null
  ```

  ```powershell
  Copy-Item build_windows_x64_vc18_Release\intern\cycles\kernel\device\cuda\kernel_sm_61.cubin.zst build_windows_x64_vc18_Release\bin\Release\5.2\scripts\addons_core\cycles\lib\
  ```

  *Done when:* the `.cubin.zst` is in `cycles\lib`. Once that folder exists, Cycles uses only
  precompiled kernels on Windows and stops trying to compile at runtime
  (`device_impl.cpp:322`). A 6.1 card picks up `kernel_sm_61`, or falls back to `sm_60`
  (`device_impl.cpp:266`).

## Phase 3: Verify

- [x] **3.1 The device is listed.** *Result:*
  `[('CUDA', 'NVIDIA GeForce GTX 1070'), ('CPU', 'Intel Core i5-3570K CPU @ 3.40GHz')]`.
  The `HIPEW initialization failed` warning is expected on a machine without AMD's HIP.

  ```powershell
  .\build_windows_x64_vc18_Release\bin\Release\BlendPhys.exe --% -b --factory-startup --python-expr "import bpy; p = bpy.context.preferences.addons['cycles'].preferences; p.refresh_devices(); print([(d.type, d.name) for d in p.devices])"
  ```

  *Done when:* the list includes `('CUDA', 'NVIDIA GeForce GTX 1070')`. In the UI, the same
  card shows under *Preferences > System > Cycles Render Devices > CUDA*.

- [x] **3.2 Render on the GPU.** *Result:* the default cube renders correctly in 90 s.
  With `--debug-cycles` before `-f`, the log shows `Found precompiled kernels`, the GTX 1070
  device being added, and `Using precompiled kernel.` for `kernel_sm_61.cubin.zst`.

  ```powershell
  .\build_windows_x64_vc18_Release\bin\Release\BlendPhys.exe -b --factory-startup -E CYCLES -o "$env:TEMP\cuda_test_#" -f 1 -- --cycles-device CUDA
  ```

  *Done when:* it saves `cuda_test_0001.png` with no CUDA or device override error in the
  output. For a check in the UI, pick the card in Preferences, set *Render Properties >
  Device* to *GPU Compute*, and press F12.

## Phase 4: Record

- [x] **4.1 Write down what was learned.** Fill in the *Rebuild costs* times and the MSVC
  answer from 1.2–1.4 (done). Then commit this file on its own:
  `git -C blender add docs/plans/CUDA_PLAN.md`, then commit with `Build: CUDA kernel for sm_61 plan`.
  *Done when:* committed.
