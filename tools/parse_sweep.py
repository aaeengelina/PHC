#!/usr/bin/env python3


"""Parse D153B_SWEEP serial logs (SWR/SWL rows) and summarize wheel thresholds.

Usage:
    python parse_sweep.py <logfile> [<logfile2> ...]
"""

from __future__ import annotations

import statistics
import sys
from pathlib import Path


def parse_kv(line: str) -> tuple[str, dict[str, str]] | None:
    parts = [p.strip() for p in line.strip().split(",")]
    if not parts or parts[0] not in ("SWR", "SWL", "CFG", "SWEEP"):
        return None
    kind = parts[0]
    kv: dict[str, str] = {}
    for p in parts[1:]:
        if "=" in p:
            k, v = p.split("=", 1)
            kv[k.strip()] = v.strip()
    return kind, kv


def median_nonzero(vals: list[int]) -> str:
    nz = [v for v in vals if v > 0]
    if not nz:
        return "NONE"
    return f"{statistics.median(nz):.0f} (min={min(nz)}, max={max(nz)}, n={len(nz)}/{len(vals)})"


def summarize_file(path: Path) -> None:
    ramps: dict[str, list[dict[str, int]]] = {"+": [], "-": []}
    ladders: dict[str, list[dict[str, int]]] = {"+": [], "-": []}
    cfgs: list[str] = []
    dones: list[str] = []

    with path.open("r", encoding="utf-8", errors="replace") as f:
        for raw in f:
            parsed = parse_kv(raw)
            if not parsed:
                continue
            kind, kv = parsed
            if kind == "CFG":
                cfgs.append(raw.strip())
            elif kind == "SWEEP" and "done" in raw:
                dones.append(raw.strip())
            elif kind == "SWR":
                d = kv.get("dir", "?")
                if d in ramps:
                    ramps[d].append({
                        "cycle": int(kv.get("cycle", 0)),
                        "L_up": int(kv.get("L_up", 0)),
                        "R_up": int(kv.get("R_up", 0)),
                        "L_dn": int(kv.get("L_dn", 0)),
                        "R_dn": int(kv.get("R_dn", 0)),
                        "L_top": int(kv.get("L_top", 0)),
                        "R_top": int(kv.get("R_top", 0)),
                    })
            elif kind == "SWL":
                d = kv.get("dir", "?")
                if d in ladders:
                    ladders[d].append({
                        "step": int(kv.get("step", 0)),
                        "pwm": int(kv.get("pwm", 0)),
                        "L_ms": int(kv.get("L_start_ms", 0)),
                        "R_ms": int(kv.get("R_start_ms", 0)),
                        "L_avg": int(kv.get("L_avg", 0)),
                        "R_avg": int(kv.get("R_avg", 0)),
                    })

    print(f"=== {path.name} ===")
    for c in cfgs[-1:]:
        print(c)
    for d in dones[-1:]:
        print(d)

    print("\n[Ramp Breakaway / Stall Summary]")
    for d in ("+", "-"):
        rows = ramps[d]
        if not rows:
            print(f"  dir={d}: no SWR rows")
            continue
        print(f"  dir={d} (n={len(rows)}):")
        print(f"    L_up (breakaway): {median_nonzero([r['L_up'] for r in rows])}")
        print(f"    R_up (breakaway): {median_nonzero([r['R_up'] for r in rows])}")
        print(f"    L_dn (stall)    : {median_nonzero([r['L_dn'] for r in rows])}")
        print(f"    R_dn (stall)    : {median_nonzero([r['R_dn'] for r in rows])}")
        l_top = statistics.mean(r["L_top"] for r in rows)
        r_top = statistics.mean(r["R_top"] for r in rows)
        ratio = (l_top / r_top) if r_top else 0.0
        print(f"    top speed avg   : L={l_top:.1f}, R={r_top:.1f}, L/R={ratio:.3f}")

    print("\n[Ladder Step Comparison]")
    for d in ("+", "-"):
        rows = ladders[d]
        if not rows:
            print(f"  dir={d}: no SWL rows")
            continue
        print(f"  dir={d}:")
        print(f"    {'PWM':>5} | {'L_ms':>5} {'R_ms':>5} | {'L_avg':>6} {'R_avg':>6} | {'L/R':>6}")
        print(f"    {'-'*5}-+-{'-'*11}-+-{'-'*13}-+-{'-'*6}")
        for r in rows:
            ratio = (r["L_avg"] / r["R_avg"]) if r["R_avg"] > 0 else 0.0
            ratio_s = f"{ratio:.3f}" if r["R_avg"] > 0 else "  N/A"
            print(
                f"    {r['pwm']:5d} | {r['L_ms']:5d} {r['R_ms']:5d} | "
                f"{r['L_avg']:6d} {r['R_avg']:6d} | {ratio_s:>6}"
            )
    print()


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print("Usage: parse_sweep.py <logfile> [<logfile2> ...]", file=sys.stderr)
        return 2
    for arg in argv[1:]:
        p = Path(arg)
        if not p.exists():
            print(f"Not found: {p}", file=sys.stderr)
            continue
        summarize_file(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
