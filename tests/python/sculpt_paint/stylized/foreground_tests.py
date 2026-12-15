# SPDX-License-Identifier: GPL-2.0-or-later
"""Use system Python with the BlendPhys binary path to run disposable UI checks."""
from pathlib import Path
import subprocess
import sys


def run(executable):
    cases = (("preview", "preview isolation"), ("refine", "refinement"),
             ("panel", "panel"), ("gpu_test", "compute"))
    for name, marker in cases:
        script = Path(__file__).with_name(name + ".py")
        result = subprocess.run(
            [executable, "--factory-startup", "--enable-event-simulate", "-noaudio", "-p",
             "0", "0", "960", "720", "-t", "4", "--python-exit-code", "1", "-P", str(script)],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=60)
        print(result.stdout, flush=True)
        if result.returncode or "Traceback" in result.stdout or "PASS " + marker not in result.stdout:
            raise RuntimeError("Failed foreground test " + name)


if __name__ == "__main__":
    run(sys.argv[1])
