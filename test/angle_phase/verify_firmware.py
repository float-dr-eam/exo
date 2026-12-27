"""把 12 月 15 日的双髋日志同时送入固件和原离线模型，逐拍比较相位、频率、有效性、圈数。"""
import io
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "doc/assets"))
import analyze_gc_valley_20261219 as study

base = study.base


def firmware(exe, left, right):
    columns = [1, 2, 3, 4, 6, 7]
    mat = np.column_stack((left[:, [0, 5]], left[:, columns], right[:, columns]))
    buf = io.StringIO()
    np.savetxt(buf, mat, fmt=["%d"] * 2 + (["%d"] * 4 + ["%.8f"] * 2) * 2)
    proc = subprocess.run([str(exe)], input=buf.getvalue(), text=True, capture_output=True, check=True)
    return np.loadtxt(io.StringIO(proc.stdout)).reshape(len(mat), 2, 2, 4)


def main():
    study.build()
    exe = study.OUT / ("gc_firmware.exe" if sys.platform == "win32" else "gc_firmware")
    subprocess.run(["g++", "-std=c++11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", "src/src",
                    "test/angle_phase/replay_firmware.cpp", "-o", str(exe)], cwd=ROOT, check=True)
    for i in base.WINDOWS:
        d = base.combine(base.serial("serial_rx_20261215_" + base.FILES[i-1][0] + ".log"))
        samples = [base.inputs(d, side) for side in ("65", "33")]
        actual = firmware(exe, *samples)
        for side, mat in enumerate(samples):
            reference, _ = study.compare(mat)
            for model, name in enumerate(("angle", "valley")):
                np.testing.assert_array_equal(actual[:, side, model], reference[name],
                                              err_msg=f"trial {i}, hip {side}, {name}")
        print(f"PASS: trial {i}, {len(actual)} bilateral frames, both models match the offline replay")


if __name__ == "__main__":
    main()
