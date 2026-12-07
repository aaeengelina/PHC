#!/usr/bin/env python3
"""Parse PHC serial logs (CFG / DBG / TRC) and report standard balance metrics.

Metrics match docs/调车交接.md:
  - Per-enable run summary: duration, first stop reason, pitch/roll/accel_norm at stop
  - When both wheels turn in the same direction (|L_dcnt|>=4 and |R_dcnt|>=4):
    cumulative |L_dcnt| / |R_dcnt| ratio and window count
  - Longest consecutive duration where right turns (|R_dcnt|>=4) while left is still (|L_dcnt|<=2)

Usage:
    python parse_log.py <logfile> [<logfile2> ...]
"""

from __future__ import annotations

import re
import sys
from pathlib import Path


KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^,\s]+)")


def parse_kv(line: str) -> dict[str, str]:
    return dict(KV_RE.findall(line))


def to_int(kv: dict[str, str], key: str, default: int = 0) -> int:
    try:
        return int(kv[key])
    except (KeyError, ValueError):
        return default


def to_float(kv: dict[str, str], key: str, default: float = 0.0) -> float:
    try:
        return float(kv[key])
    except (KeyError, ValueError):
        return default


def analyze_file(path: Path) -> None:
    cfgs: list[str] = []
    runs: list[dict] = []
    cur: dict | None = None

    def flush_run() -> None:
        nonlocal cur
        if cur is not None:
            runs.append(cur)
            cur = None

    with path.open("r", encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue
            if line.startswith("CFG,"):
                flush_run()
                cfgs.append(line)
                continue
            if not line.startswith("DBG,"):
                continue

            kv = parse_kv(line)
            run_flag = to_int(kv, "run", 0)
            stop = kv.get("stop", "none")
            t_ms = to_int(kv, "t_ms", 0)
            l_cps = to_int(kv, "L_cps", 0)
            r_cps = to_int(kv, "R_cps", 0)
            enc_ms = to_int(kv, "enc_ms", 0)
            l_pwm = to_int(kv, "L_pwm", 0)
            r_pwm = to_int(kv, "R_pwm", 0)

            if run_flag == 1 and cur is None:
                cur = {
                    "t_start": t_ms,
                    "t_end": t_ms,
                    "frames": 0,
                    "both_l": 0,
                    "both_r": 0,
                    "both_win": 0,
                    "r_only_streak": 0,
                    "r_only_max": 0,
                    "l_only_streak": 0,
                    "l_only_max": 0,
                    "max_pwm": 0,
                    "stop": "running",
                    "stop_detail": "",
                }

            if cur is not None:
                if run_flag == 1:
                    cur["t_end"] = t_ms
                    cur["frames"] += 1
                    cur["max_pwm"] = max(cur["max_pwm"], abs(l_pwm), abs(r_pwm))
                    if enc_ms > 0:
                        al, ar = abs(l_cps), abs(r_cps)
                        # Same-direction motion: L_cps and -R_cps share sign.
                        # 400 cps corresponds to >=4 counts / 10 ms; <=200 cps is near-still.
                        same_dir = (l_cps * (-r_cps)) > 0
                        if same_dir and al >= 400 and ar >= 400:
                            cur["both_l"] += al
                            cur["both_r"] += ar
                            cur["both_win"] += 1
                        if ar >= 400 and al <= 200:
                            cur["r_only_streak"] += 1
                            cur["r_only_max"] = max(cur["r_only_max"], cur["r_only_streak"])
                        else:
                            cur["r_only_streak"] = 0
                        if al >= 400 and ar <= 200:
                            cur["l_only_streak"] += 1
                            cur["l_only_max"] = max(cur["l_only_max"], cur["l_only_streak"])
                        else:
                            cur["l_only_streak"] = 0
                else:
                    cur["t_end"] = t_ms
                    cur["stop"] = stop
                    fault = kv.get("trip_imu", "")
                    anorm = kv.get("trip_accel_g", "")
                    pitch = kv.get("trip_pitch", kv.get("pitch", ""))
                    cur["stop_detail"] = f"imu={fault} pitch={pitch} anorm={anorm}".strip()
                    flush_run()

    flush_run()

    print(f"=== {path.name} ===")
    print(f"CFG lines: {len(cfgs)}, Enable runs: {len(runs)}")
    if cfgs:
        print(f"Last CFG : {cfgs[-1]}")
    if not runs:
        print("  (no enabled runs)\n")
        return

    tot_l = sum(r["both_l"] for r in runs)
    tot_r = sum(r["both_r"] for r in runs)
    tot_win = sum(r["both_win"] for r in runs)
    max_r_only = max(r["r_only_max"] for r in runs)
    stop_counts: dict[str, int] = {}

    print(
        f"  {'#':>2} | {'dur_s':>6} | {'frames':>6} | {'both_w':>6} | "
        f"{'L/R':>6} | {'R_only_max':>10} | {'stop':<14} | detail"
    )
    print(f"  {'-'*2}-+-{'-'*6}-+-{'-'*6}-+-{'-'*6}-+-{'-'*6}-+-{'-'*10}-+-{'-'*14}-+-{'-'*24}")
    for i, r in enumerate(runs, 1):
        dur_s = max(0, r["t_end"] - r["t_start"]) / 1000.0
        ratio = f"{r['both_l'] / r['both_r']:.3f}" if r["both_r"] > 0 else "  N/A"
        stop_counts[r["stop"]] = stop_counts.get(r["stop"], 0) + 1
        print(
            f"  {i:2d} | {dur_s:6.2f} | {r['frames']:6d} | {r['both_win']:6d} | "
            f"{ratio:>6} | {r['r_only_max']:4d} ({r['r_only_max']*0.1:4.1f}s) | "
            f"{r['stop']:<14} | {r['stop_detail']}"
        )

    agg_ratio = f"{tot_l / tot_r:.3f}" if tot_r > 0 else "N/A"
    print(
        f"Summary: both_windows={tot_win}, cumulative L/R={agg_ratio}, "
        f"longest R-only={max_r_only} frames (~{max_r_only*0.1:.1f}s), "
        f"stops={stop_counts}\n"
    )


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print("Usage: parse_log.py <logfile> [<logfile2> ...]", file=sys.stderr)
        return 2
    for arg in argv[1:]:
        p = Path(arg)
        if not p.exists():
            print(f"Not found: {p}", file=sys.stderr)
            continue
        analyze_file(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))

