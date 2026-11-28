#!/usr/bin/env python3
"""
Proves the simulator runs the same control logic as the firmware.

Compiles firmware/App/Src/{line_logic,pid,line_follow,tuning}.c for your PC
with gcc, feeds 20 000 random sensor frames to both the C code and the
Python port in sim/lf_sim.py, and compares the outputs.

Run it after you change line_logic.c, pid.c or line_follow.c. If it fails,
update the matching class in sim/lf_sim.py.

    python tools/check_equivalence.py
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "firmware" / "App" / "Src"
INC = ROOT / "firmware" / "App" / "Inc"
sys.path.insert(0, str(ROOT / "sim"))
import lf_sim as s  # noqa: E402

exe = Path(tempfile.gettempdir()) / "lf_equiv"
files = [ROOT / "tools" / "equiv_harness.c"] + [SRC / f for f in
         ("line_logic.c", "pid.c", "line_follow.c", "tuning.c")]
subprocess.run(["gcc", "-O1", f"-I{INC}", "-o", str(exe), *map(str, files), "-lm"], check=True)

cfg = s.load_config(s.DEFAULT_CONFIG)
rng = np.random.default_rng(3)
N, pos, rows = 20000, 0.0, []
lo, hi = int(cfg["LINE_DEFAULT_MIN"]), int(cfg["LINE_DEFAULT_MAX"])
for k in range(N):
    pos = float(np.clip(pos + rng.normal(0, 0.15), -6, 6))
    gone = (k // 400) % 7 == 6            # stretches with no line at all
    cov = np.exp(-((np.arange(10) - 4.5 - pos) ** 2) / 1.2) * (0 if gone else 1)
    cov = cov + rng.normal(0, 0.03, 10)
    rows.append(np.clip(lo + cov * (hi - lo), 0, 65535).astype(int))

inp = "\n".join(" ".join(map(str, r)) for r in rows)
out = subprocess.run([str(exe)], input=inp, capture_output=True, text=True).stdout.split("\n")

logic = s.LineLogic(cfg, [lo] * 10, [hi] * 10)
lf = s.LineFollower(cfg)
worst = 0.0
seen = [0, 0, 0, 0]          # tracking, searching, lost, gap
for i, (r, line) in enumerate(zip(rows, out)):
    rd = logic.process(list(r))
    st, l, rr = lf.step(rd, cfg["CONTROL_PERIOD_MS"] / 1000)
    cst, cp, cl, cr = line.split()
    if int(cst) != st:
        sys.exit(f"MISMATCH at step {i}: C state {cst}, Python state {st}")
    worst = max(worst, abs(float(cp) - rd["position"]), abs(float(cl) - l), abs(float(cr) - rr))
    seen[st] += 1
    if st == 2:
        lf = s.LineFollower(cfg)

print(f"{N} steps, worst difference {worst:.2e}  "
      f"(tracking={seen[0]} gap={seen[3]} searching={seen[1]} lost={seen[2]})")
sys.exit(0 if worst < 1e-3 else 1)
