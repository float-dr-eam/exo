"""Compare production C++ revisions using identical synthetic/log snapshots."""
from pathlib import Path
import argparse
import json
import math
import re
import subprocess


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / ".pio/encoder_gait_compare"
BASE = "0387394"
DT_US = 2000
PAUSE_S = 8.0
RESUME_S = 8.4
STOP_S = 16.4


def compile_replays():
    headers = OUT / "baseline"
    headers.mkdir(parents=True, exist_ok=True)
    for name in ("EncoderGaitEstimator.h", "EncoderDofc.h", "EncoderResearch.h"):
        contents = subprocess.check_output(["git", "show", f"{BASE}:src/src/{name}"], cwd=ROOT)
        (headers / name).write_bytes(contents)
    for mode, include, flags in (
        ("before", headers, []),
        ("after", ROOT / "src/src", ["-DENCODER_REPLAY_V2"]),
    ):
        subprocess.run(["g++", "-std=c++11", "-O2", "-Wall", "-Wextra", "-Werror",
                        f"-I{include}", *flags, str(Path(__file__).with_name("replay.cpp")),
                        "-o", str(OUT / f"{mode}.exe")], check=True)


def synthetic():
    yield "0.5"
    for i in range(9001):
        t = i * DT_US / 1e6
        motion_t = min(t, PAUSE_S) + max(0.0, min(t, STOP_S) - RESUME_S)
        active = t < PAUSE_S or RESUME_S <= t < STOP_S
        phase = math.pi * motion_t
        q = .4 * math.cos(phase)
        v = -.4 * math.pi * math.sin(phase) if active else 0.0
        now = 1000 + i * DT_US
        yield f"{now} 1 {q} {v} {i+1} 1 {now} 1 {-q} {-v} {i+1} 1 {now} 1"


def from_log(path, gain, gearing):
    yield str(gain)
    sides = {}
    for line in path.read_text(encoding="utf-8-sig", errors="replace").splitlines():
        match = re.search(r"\[M(65|33)\] (.*)", line)
        if not match:
            continue
        side, payload = match.groups()
        row = dict(re.findall(r"(\w+)=([^\s]+)", payload))
        if not {"log_us", "Pr", "V", "seq", "ep", "rx_us", "valid", "pv", "st", "en"} <= row.keys():
            continue
        sides[side] = row
        if len(sides) != 2 or sides["65"]["log_us"] != sides["33"]["log_us"]:
            continue
        left, right = sides.pop("65"), sides.pop("33")
        fields = [left["log_us"], str(int(all(s["en"] == "1" and s["st"] == "2" for s in (left, right))))]
        for s in (left, right):
            fields.extend([str(float(s["Pr"]) / gearing), str(float(s["V"]) / gearing),
                           s["seq"], s["ep"], s["rx_us"],
                           str(int(s["valid"] == "1" and s["pv"] == "1"))])
        yield " ".join(fields)


def run(mode, data):
    result = subprocess.run([str(OUT / f"{mode}.exe")], input=data, text=True,
                            capture_output=True, check=True)
    header, *lines = result.stdout.splitlines()
    return [dict(zip(header.split(","), (float(v) if v else None for v in line.split(","))))
            for line in lines]


def summarize(rows):
    def drops(key):
        return sum(a[key] == 1 and b[key] == 0 for a, b in zip(rows, rows[1:]))

    return {
        "samples": len(rows),
        "g_l_valid_samples": sum(r["g_l"] for r in rows),
        "g_r_valid_samples": sum(r["g_r"] for r in rows),
        "gd_valid_samples": sum(r["d_ok"] for r in rows),
        "gd_valid_to_invalid": drops("d_ok"),
        "gd_warm_to_cold": drops("d_warm"),
        "abs_tau_peak_nm": max(abs(r["tau"]) for r in rows),
        "control_cycles_l": rows[-1]["cycles_l"],
        "control_cycles_r": rows[-1]["cycles_r"],
    }


def synthetic_summary(rows):
    stats = summarize(rows)
    def after(t):
        return (r for r in rows if r["us"] >= 1000 + t * 1e6 - 0.5)

    def latency(t, field, value):
        found = next((r for r in after(t) if r[field] == value), None)
        return round((found["us"] - 1000) / 1e6 - t, 6) if found else None

    tail = list(after(STOP_S))
    stats.update(g_after_resume_s=latency(RESUME_S, "g_l", 1),
                 gd_after_resume_s=latency(RESUME_S, "d_ok", 1),
                 gd_warm_at_resume=next(after(RESUME_S))["d_warm"],
                 g_invalid_after_stop_s=latency(STOP_S, "g_l", 0),
                 gd_invalid_after_stop_s=latency(STOP_S, "d_ok", 0),
                 gd_tail_abs_nm_s=round(sum(abs(r["tau"]) for r in tail) * DT_US / 1e6, 7),
                 gd_tail_peak_nm=max(abs(r["tau"]) for r in tail))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="*", type=Path)
    parser.add_argument("--gearing", default=1.0, type=float)
    parser.add_argument("--gain", default=.5, type=float,
                        help="Replay gain for log inputs (separate from captured parameters)")
    args = parser.parse_args()
    if not math.isfinite(args.gearing) or args.gearing <= 0:
        parser.error("gearing must be finite and positive")
    compile_replays()
    modes = ("before", "after")
    data = "\n".join(synthetic())
    summary = {"baseline_revision": BASE, "synthetic_500hz": {
        mode: synthetic_summary(run(mode, data)) for mode in modes}}
    for log in args.logs:
        data = "\n".join(from_log(log, args.gain, args.gearing))
        summary[log.name] = {"replay_gain": args.gain, "gearing": args.gearing,
                             **{mode: summarize(run(mode, data)) for mode in modes}}
    rendered = json.dumps(summary, indent=2)
    (OUT / "metrics.json").write_text(rendered + "\n", encoding="utf-8")
    print(rendered)


if __name__ == "__main__":
    main()
