#!/usr/bin/env python3
"""
ASFALT V2 - line follower simulator.

* Reads every tuning number from firmware/App/Inc/app_config.h, so the sim
  and the robot always run the same PID gains / speeds.
* Runs the SAME control logic as the firmware (line_logic.c, pid.c,
  line_follow.c ported line by line) at the firmware's control rate.
* Simulates: 10 analog reflectance sensors (with blur + noise), motor lag,
  motor deadband/friction, differential-drive kinematics.

Usage examples
    python lf_sim.py                              # default track, plot
    python lf_sim.py --track sharp                # 90 deg corners + hairpin
    python lf_sim.py --image mytrack.png --mm-per-px 2
    python lf_sim.py --set TUNE_KP=1.2 TUNE_BASE_SPEED=0.6
    python lf_sim.py --sweep TUNE_KP=0.4:1.6:7 TUNE_KD=0.01:0.07:7
    python lf_sim.py --animate

Requires: numpy, matplotlib, pillow     (pip install numpy matplotlib pillow)
"""
from __future__ import annotations

import argparse
import itertools
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

HERE = Path(__file__).resolve().parent
DEFAULT_CONFIG = HERE.parent / "firmware" / "App" / "Inc" / "app_config.h"


# --------------------------------------------------------------------------
# 1. Config parsing (app_config.h -> dict)
# --------------------------------------------------------------------------
DEFINE_RE = re.compile(r"^\s*#define\s+([A-Z0-9_]+)\s+(-?[0-9.]+)f?\b")


def load_config(path: Path) -> dict[str, float]:
    cfg: dict[str, float] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        m = DEFINE_RE.match(line)
        if m:
            cfg[m.group(1)] = float(m.group(2))
    return cfg


def apply_overrides(cfg: dict[str, float], items: list[str]) -> None:
    for it in items or []:
        k, v = it.split("=", 1)
        k = k.strip().upper()
        if k not in cfg:
            sys.exit(f"Unknown parameter {k!r}. Known: {', '.join(sorted(cfg))}")
        cfg[k] = float(v)


# --------------------------------------------------------------------------
# 2. Physical robot model (things the firmware does not know)
#    Measure these on the real robot - see docs/SIMULATION.md
# --------------------------------------------------------------------------
@dataclass
class Plant:
    v_max: float = 1.5          # m/s wheel surface speed at 100 % duty
    tau: float = 0.035          # s, motor + inertia time constant
    friction: float = 0.06      # duty fraction lost to static friction
    sensor_noise: float = 0.02  # fraction of full contrast (1 sigma)
    spot_mm: float = 2.5        # sensor spot blur (gaussian sigma)
    adc_floor: int = 6000       # raw ADC on white floor
    adc_line: int = 48000       # raw ADC on black line
    latency_ms: float = 0.0     # extra sensor->motor delay
    physics_dt: float = 0.0005  # s


# --------------------------------------------------------------------------
# 3. Tracks
# --------------------------------------------------------------------------
# Segments: ("S", length_m) straight, ("A", radius_m, angle_deg) arc,
# positive angle = left turn.
TRACKS: dict[str, list[tuple]] = {
    "oval": [("S", 1.2), ("A", 0.30, 180), ("S", 1.2), ("A", 0.30, 180)],
    "competition": [
        ("S", 0.8), ("A", 0.25, 90), ("S", 0.4), ("A", 0.15, -90),
        ("A", 0.15, 90), ("S", 0.3), ("A", 0.35, 90), ("S", 0.9),
        ("A", 0.12, 180), ("S", 0.3), ("A", 0.2, -90), ("A", 0.2, 90),
        ("S", 0.5), ("A", 0.30, 90), ("S", 0.6),
    ],
    "sharp": [
        ("S", 0.8), ("A", 0.01, 90), ("S", 0.5), ("A", 0.01, -90),
        ("S", 0.5), ("A", 0.08, -180), ("S", 0.3), ("A", 0.01, 90),
        ("S", 0.2), ("A", 0.01, 90), ("S", 0.6),
    ],
    "zigzag": [("S", 0.4)] + [("A", 0.18, a) for a in (60, -120, 120, -120, 120, -60)]
              + [("S", 0.6)],
}


@dataclass
class Track:
    img: np.ndarray            # float32, 1.0 = line, 0.0 = floor (blurred)
    mm_per_px: float
    origin_mm: tuple[float, float]   # world mm of pixel (0,0)
    centerline: np.ndarray | None    # (N,2) metres, None for image tracks
    start: tuple[float, float, float]  # x, y (m), heading (rad)
    cum_len: np.ndarray | None = None

    def sample(self, x_m: float, y_m: float) -> float:
        px = (x_m * 1000.0 - self.origin_mm[0]) / self.mm_per_px
        py = (y_m * 1000.0 - self.origin_mm[1]) / self.mm_per_px
        h, w = self.img.shape
        ix, iy = int(px), int(py)
        if 0 <= ix < w - 1 and 0 <= iy < h - 1:
            fx, fy = px - ix, py - iy                       # bilinear
            a = self.img[iy, ix] * (1 - fx) + self.img[iy, ix + 1] * fx
            b = self.img[iy + 1, ix] * (1 - fx) + self.img[iy + 1, ix + 1] * fx
            return float(a * (1 - fy) + b * fy)
        return 0.0


def build_centerline(segs, step=0.002):
    x, y, th = 0.0, 0.0, 0.0
    pts = [(x, y)]
    for s in segs:
        if s[0] == "S":
            n = max(1, int(s[1] / step))
            for _ in range(n):
                x += math.cos(th) * s[1] / n
                y += math.sin(th) * s[1] / n
                pts.append((x, y))
        else:
            r, ang = s[1], math.radians(s[2])
            n = max(2, int(abs(ang) * r / step) + 2)
            for _ in range(n):
                th += ang / n
                x += math.cos(th) * abs(ang) * r / n
                y += math.sin(th) * abs(ang) * r / n
                pts.append((x, y))
    return np.array(pts)


def make_segment_track(name, line_width_mm=19.0, mm_per_px=1.0, spot_mm=2.5):
    cl = build_centerline(TRACKS[name])
    margin = 150.0
    mn = cl.min(axis=0) * 1000 - margin
    mx = cl.max(axis=0) * 1000 + margin
    w = int((mx[0] - mn[0]) / mm_per_px) + 1
    h = int((mx[1] - mn[1]) / mm_per_px) + 1
    im = Image.new("L", (w, h), 0)
    d = ImageDraw.Draw(im)
    pix = [((p[0] * 1000 - mn[0]) / mm_per_px, (p[1] * 1000 - mn[1]) / mm_per_px) for p in cl]
    d.line(pix, fill=255, width=max(1, int(round(line_width_mm / mm_per_px))), joint="curve")
    r = line_width_mm / mm_per_px / 2
    for p in (pix[0], pix[-1]):
        d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=255)
    im = im.filter(ImageFilter.GaussianBlur(spot_mm / mm_per_px))
    arr = np.asarray(im, dtype=np.float32) / 255.0
    seg = np.diff(cl, axis=0)
    cum = np.concatenate([[0], np.cumsum(np.hypot(seg[:, 0], seg[:, 1]))])
    th0 = math.atan2(cl[5, 1] - cl[0, 1], cl[5, 0] - cl[0, 0])
    return Track(arr, mm_per_px, (mn[0], mn[1]), cl, (cl[0, 0], cl[0, 1], th0), cum)


def make_image_track(path, mm_per_px, start, spot_mm=2.5, dark_line=True):
    im = Image.open(path).convert("L")
    if dark_line:
        im = Image.eval(im, lambda v: 255 - v)
    im = im.transpose(Image.FLIP_TOP_BOTTOM)    # image y-down -> world y-up
    im = im.filter(ImageFilter.GaussianBlur(spot_mm / mm_per_px))
    arr = np.asarray(im, dtype=np.float32) / 255.0
    arr = np.clip((arr - 0.1) / 0.8, 0, 1)
    x, y, hd = start
    return Track(arr, mm_per_px, (0.0, 0.0), None, (x / 1000, y / 1000, math.radians(hd)))


# --------------------------------------------------------------------------
# 4. Firmware logic, ported from C (keep in sync with firmware/App/Src)
# --------------------------------------------------------------------------
def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class LineLogic:                       # line_logic.c
    def __init__(self, cfg, cal_min, cal_max):
        self.c = cfg
        self.n = int(cfg["LINE_SENSOR_COUNT"])
        self.half = (self.n - 1) * 0.5
        self.cmin, self.cmax = cal_min, cal_max

    def process(self, raw):
        c = self.c
        weighted, total, active = 0.0, 0, 0
        values = [0] * self.n
        for i in range(self.n):
            src = (self.n - 1 - i) if c["LINE_SENSOR_REVERSED"] else i
            span = self.cmax[src] - self.cmin[src]
            v = int((raw[src] - self.cmin[src]) * 1000 / span) if span > 0 else 0
            v = int(clamp(v, 0, 1000))
            if not c["LINE_GIVES_HIGH_ADC"]:
                v = 1000 - v
            if v < c["LINE_NOISE_FLOOR"]:
                v = 0
            values[i] = v
            total += v
            weighted += v * (i - self.half)
            if v >= c["LINE_ACTIVE_LEVEL"]:
                active += 1
        on_line = total >= c["LINE_DETECT_SUM"]
        return dict(values=values, on_line=on_line,
                    crossing=active >= c["LINE_CROSSING_COUNT"],
                    position=(weighted / total) / self.half if on_line else 0.0)


class PID:                             # pid.c
    def __init__(self):
        self.reset()

    def reset(self):
        self.integral = self.prev = self.d_f = 0.0
        self.primed = False

    def update(self, g, e, dt):
        p = g["kp"] * e
        d_raw = (e - self.prev) / dt if self.primed else 0.0
        tau = g["tau"]
        a = tau / (tau + dt) if tau > 0 else 0.0
        self.d_f = a * self.d_f + (1 - a) * d_raw
        d = g["kd"] * self.d_f
        ic = clamp(self.integral + g["ki"] * e * dt, -g["ilim"], g["ilim"])
        u = p + ic + d
        if not ((u > g["olim"] and e > 0) or (u < -g["olim"] and e < 0)):
            self.integral = ic
        self.prev, self.primed = e, True
        return clamp(p + self.integral + d, -g["olim"], g["olim"])


class LineFollower:                    # line_follow.c
    TRACKING, SEARCHING, LOST, GAP = 0, 1, 2, 3

    def __init__(self, cfg):
        self.c = cfg
        self.pid = PID()
        self.last_pos = self.base = self.steer = self.lost_s = self.gap_s = 0.0
        self.steer_avg = 0.0
        self.searching = False

    def step(self, rd, dt):
        c = self.c
        g = dict(kp=c["TUNE_KP"], ki=c["TUNE_KI"], kd=c["TUNE_KD"],
                 tau=c["TUNE_D_FILTER_TAU_S"], ilim=c["TUNE_I_LIMIT"],
                 olim=c["TUNE_STEER_LIMIT"])
        if not rd["on_line"]:
            if not self.searching:     # gap rule: centred at loss => straight on
                if (abs(self.last_pos) <= c["LINE_GAP_CENTER_MAX"]
                        and self.gap_s + 0.5 * dt < c["LINE_GAP_MAX_MS"] * 0.001):
                    if self.gap_s == 0.0:
                        self.pid.reset()
                    self.gap_s += dt
                    l, r = self._fit(self.base + self.steer_avg, self.base - self.steer_avg)
                    return self.GAP, l, r
                self.searching = True
            self.lost_s += dt
            if self.lost_s + 0.5 * dt >= c["LINE_LOST_TIMEOUT_MS"] * 0.001:
                return self.LOST, 0.0, 0.0
            s = c["TUNE_LOST_SPIN_SPEED"]
            self.base = 0.0
            self.pid.reset()
            return (self.SEARCHING, s, -s) if self.last_pos >= 0 else (self.SEARCHING, -s, s)
        self.lost_s = self.gap_s = 0.0
        self.searching = False
        err = 0.0 if rd["crossing"] else rd["position"]
        self.last_pos = err
        target = c["TUNE_BASE_SPEED"] * (1 - c["TUNE_CURVE_SLOWDOWN"] * abs(err))
        floor_ = min(c["TUNE_CURVE_MIN_BASE"], c["TUNE_BASE_SPEED"])
        target = max(target, floor_)
        step = c["TUNE_ACCEL_PER_S"] * dt
        self.base = self.base + step if target > self.base + step else target
        self.steer = self.pid.update(g, err, dt)
        tau = c["LINE_GAP_STEER_TAU_MS"] * 0.001
        self.steer_avg += (self.steer - self.steer_avg) * (dt / (tau + dt))
        l, r = self._fit(self.base + self.steer, self.base - self.steer)
        return self.TRACKING, l, r

    def _fit(self, l, r):              # fit_into_limits()
        lo, hi = self.c["TUNE_MIN_SPEED"], self.c["TUNE_MAX_SPEED"]
        if l > hi: r -= l - hi; l = hi
        if r > hi: l -= r - hi; r = hi
        return clamp(l, lo, hi), clamp(r, lo, hi)


def motor_out(cmd, deadband):          # motor.c deadband compensation
    m = abs(cmd)
    if m < 0.001:
        return 0.0
    m = min(1.0, deadband + m * (1 - deadband))
    return math.copysign(m, cmd)


# --------------------------------------------------------------------------
# 5. Simulation
# --------------------------------------------------------------------------
@dataclass
class Result:
    t: list = field(default_factory=list)
    x: list = field(default_factory=list)
    y: list = field(default_factory=list)
    pos: list = field(default_factory=list)
    left: list = field(default_factory=list)
    right: list = field(default_factory=list)
    speed: list = field(default_factory=list)
    status: list = field(default_factory=list)
    outcome: str = ""
    lap_time: float = float("nan")
    progress: float = 0.0
    max_dev_mm: float = 0.0
    mean_abs_err: float = 0.0


def simulate(cfg, plant: Plant, track: Track, t_max=40.0, seed=1, record=True) -> Result:
    rng = np.random.default_rng(seed)
    n = int(cfg["LINE_SENSOR_COUNT"])
    pitch = cfg["SENSOR_PITCH_MM"] / 1000
    fwd = cfg["SENSOR_FORWARD_MM"] / 1000
    wb = cfg["WHEEL_BASE_MM"] / 1000
    half = (n - 1) * 0.5
    offs = [(fwd, (half - i) * pitch) for i in range(n)]  # i=0 (LNF1) on the left

    hi_adc = cfg["LINE_GIVES_HIGH_ADC"]
    a_floor, a_line = (plant.adc_floor, plant.adc_line) if hi_adc else (plant.adc_line, plant.adc_floor)
    cal_min = [min(a_floor, a_line)] * n
    cal_max = [max(a_floor, a_line)] * n
    logic = LineLogic(cfg, cal_min, cal_max)
    lf = LineFollower(cfg)

    x, y, th = track.start
    vl = vr = 0.0
    cmd_l = cmd_r = 0.0
    dt_ctrl = cfg["CONTROL_PERIOD_MS"] / 1000
    sub = max(1, int(round(dt_ctrl / plant.physics_dt)))
    pdt = dt_ctrl / sub
    delay_steps = int(round(plant.latency_ms / 1000 / dt_ctrl))
    pipe = [(0.0, 0.0)] * delay_steps

    res = Result()
    cl = track.centerline
    idx = 0
    total_len = track.cum_len[-1] if cl is not None else None
    errs = []
    t = 0.0
    res.outcome = "timeout"
    while t < t_max:
        # --- sensors
        c, s = math.cos(th), math.sin(th)
        raw = []
        for fx, fy in offs:
            cov = track.sample(x + fx * c - fy * s, y + fx * s + fy * c)
            cov += rng.normal(0, plant.sensor_noise)
            raw.append(int(clamp(a_floor + cov * (a_line - a_floor), 0, 65535)))
        rd = logic.process(raw)

        # --- controller
        st, l, r = lf.step(rd, dt_ctrl)
        if st == LineFollower.LOST:
            res.outcome = "line lost"
            break
        dl = cfg["MOTOR_DEADBAND"]
        pipe.append((motor_out(l, dl), motor_out(r, dl)))
        cmd_l, cmd_r = pipe.pop(0)

        # --- physics
        for _ in range(sub):
            for side in (0, 1):
                d = cmd_l if side == 0 else cmd_r
                m = max(0.0, abs(d) - plant.friction) / (1 - plant.friction)
                target = math.copysign(m * plant.v_max, d)
                if side == 0:
                    vl += (target - vl) * pdt / plant.tau
                else:
                    vr += (target - vr) * pdt / plant.tau
            v = 0.5 * (vl + vr)
            w = (vr - vl) / wb
            x += v * math.cos(th) * pdt
            y += v * math.sin(th) * pdt
            th += w * pdt
        t += dt_ctrl

        # --- progress along centerline (local search)
        if cl is not None:
            # small window only: at crossings the other branch is far away
            # in index, so the tracker can't jump onto it
            lo_i, hi_i = max(0, idx - 10), min(len(cl), idx + 80)
            dd = np.hypot(cl[lo_i:hi_i, 0] - x, cl[lo_i:hi_i, 1] - y)
            k = int(np.argmin(dd))
            idx = lo_i + k
            res.max_dev_mm = max(res.max_dev_mm, float(dd[k]) * 1000)
            if dd[k] > 0.08:        # axle 8 cm off the line = off the track
                res.outcome = "left the track"
                break
            res.progress = track.cum_len[idx] / total_len
            # finished when the sensor bar (ahead of the axle) reaches the end
            if total_len - track.cum_len[idx] <= fwd + 0.01:
                res.outcome, res.lap_time = "finished", t
                break
        if rd["on_line"]:
            errs.append(abs(rd["position"]))

        if record:
            res.t.append(t); res.x.append(x); res.y.append(y)
            res.pos.append(rd["position"] if rd["on_line"] else float("nan"))
            res.left.append(l); res.right.append(r)
            res.speed.append(0.5 * (vl + vr)); res.status.append(st)
    if cl is None and res.outcome == "timeout":
        res.outcome = "ran t-max"      # image tracks have no lap timing
    res.mean_abs_err = float(np.mean(errs)) if errs else float("nan")
    return res


# --------------------------------------------------------------------------
# 6. Output
# --------------------------------------------------------------------------
def summary(res: Result, cfg) -> str:
    if res.outcome == "ran t-max":
        return (f"outcome=ran {res.t[-1] if res.t else 0:.1f}s without losing the line  "
                f"mean|err|={res.mean_abs_err:.3f}  (no lap timing on image tracks)")
    s = (f"outcome={res.outcome:9s}  progress={res.progress*100:5.1f}%  "
         f"lap={res.lap_time:6.2f}s  max_dev={res.max_dev_mm:5.1f}mm  "
         f"mean|err|={res.mean_abs_err:.3f}")
    return s


def plot(res: Result, track: Track, cfg, out: Path):
    # A standalone Figure renders off-screen without switching pyplot's
    # backend, so --animate can still open a window afterwards.
    from matplotlib.figure import Figure

    fig = Figure(figsize=(13, 8))
    ax = fig.add_subplot(1, 2, 1)
    h, w = track.img.shape
    ext = [track.origin_mm[0] / 1000, (track.origin_mm[0] + w * track.mm_per_px) / 1000,
           track.origin_mm[1] / 1000, (track.origin_mm[1] + h * track.mm_per_px) / 1000]
    ax.imshow(track.img, cmap="Greys", origin="lower", extent=ext, vmin=0, vmax=1.5)
    sc = ax.scatter(res.x, res.y, c=res.speed, s=2, cmap="viridis")
    fig.colorbar(sc, ax=ax, label="speed (m/s)", shrink=0.7)
    ax.set_aspect("equal")
    ax.set_title(f"Path - {res.outcome}, lap {res.lap_time:.2f}s")
    ax.set_xlabel("m"); ax.set_ylabel("m")

    a1 = fig.add_subplot(3, 2, 2)
    a1.plot(res.t, res.pos, lw=0.8)
    a1.axhline(0, color="k", lw=0.5)
    a1.set_ylabel("line position (-1..1)"); a1.set_ylim(-1.1, 1.1)
    a1.set_title(f"Kp={cfg['TUNE_KP']} Ki={cfg['TUNE_KI']} Kd={cfg['TUNE_KD']} "
                 f"base={cfg['TUNE_BASE_SPEED']}")
    a2 = fig.add_subplot(3, 2, 4, sharex=a1)
    a2.plot(res.t, res.left, lw=0.8, label="left")
    a2.plot(res.t, res.right, lw=0.8, label="right")
    a2.set_ylabel("motor cmd"); a2.legend(loc="upper right")
    a3 = fig.add_subplot(3, 2, 6, sharex=a1)
    a3.plot(res.t, res.speed, lw=0.8)
    a3.set_ylabel("speed m/s"); a3.set_xlabel("time s")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"saved {out}")


def animate(res: Result, track: Track, cfg):
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    if matplotlib.get_backend().lower() in ("agg", "pdf", "ps", "svg", "cairo", "template"):
        print(f"--animate needs a window, but matplotlib's backend is "
              f"'{matplotlib.get_backend()}' (no display). On Windows/macOS this "
              f"usually means tkinter is missing; on Linux install python3-tk.")
        return
    fig, ax = plt.subplots(figsize=(8, 7))
    h, w = track.img.shape
    ext = [track.origin_mm[0] / 1000, (track.origin_mm[0] + w * track.mm_per_px) / 1000,
           track.origin_mm[1] / 1000, (track.origin_mm[1] + h * track.mm_per_px) / 1000]
    ax.imshow(track.img, cmap="Greys", origin="lower", extent=ext, vmin=0, vmax=1.5)
    trail, = ax.plot([], [], "r-", lw=1)
    dot, = ax.plot([], [], "bo", ms=6)
    ax.set_aspect("equal")
    stride = max(1, int(0.02 / (cfg["CONTROL_PERIOD_MS"] / 1000)))   # 50 fps

    def upd(f):
        i = min(f * stride, len(res.x) - 1)
        trail.set_data(res.x[:i], res.y[:i])
        dot.set_data([res.x[i]], [res.y[i]])
        ax.set_title(f"t={res.t[i]:.2f}s  v={res.speed[i]:.2f} m/s")
        return trail, dot

    _anim = FuncAnimation(fig, upd, frames=len(res.x) // stride + 1, interval=20)
    plt.show()


def parse_sweep(items):
    axes = []
    for it in items:
        k, rng = it.split("=", 1)
        a, b, n = rng.split(":")
        axes.append((k.upper(), np.linspace(float(a), float(b), int(n))))
    return axes


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--track", default="competition", choices=sorted(TRACKS))
    ap.add_argument("--image", type=Path, help="PNG/JPG of a track (dark line on light floor)")
    ap.add_argument("--mm-per-px", type=float, default=2.0, help="scale for --image")
    ap.add_argument("--start", type=float, nargs=3, metavar=("X_MM", "Y_MM", "HEADING_DEG"),
                    help="start pose for --image (y measured from image bottom)")
    ap.add_argument("--line-width", type=float, default=19.0, help="mm")
    ap.add_argument("--set", nargs="*", default=[], metavar="NAME=VALUE",
                    help="override app_config.h values, e.g. TUNE_KP=1.1")
    ap.add_argument("--sweep", nargs="*", metavar="NAME=start:stop:n",
                    help="grid search, e.g. TUNE_KP=0.4:1.6:7 TUNE_KD=0.01:0.07:7")
    ap.add_argument("--v-max", type=float, default=Plant.v_max)
    ap.add_argument("--tau", type=float, default=Plant.tau)
    ap.add_argument("--friction", type=float, default=Plant.friction)
    ap.add_argument("--noise", type=float, default=Plant.sensor_noise)
    ap.add_argument("--latency-ms", type=float, default=0.0)
    ap.add_argument("--t-max", type=float, default=40.0)
    ap.add_argument("--out", type=Path, default=Path("sim_result.png"))
    ap.add_argument("--animate", action="store_true")
    args = ap.parse_args()

    cfg = load_config(args.config)
    apply_overrides(cfg, args.set)
    plant = Plant(v_max=args.v_max, tau=args.tau, friction=args.friction,
                  sensor_noise=args.noise, latency_ms=args.latency_ms)

    if args.image:
        if not args.start:
            sys.exit("--image needs --start X_MM Y_MM HEADING_DEG")
        track = make_image_track(args.image, args.mm_per_px, args.start, plant.spot_mm)
    else:
        track = make_segment_track(args.track, args.line_width, 1.0, plant.spot_mm)

    if args.sweep:
        axes = parse_sweep(args.sweep)
        rows = []
        for combo in itertools.product(*[v for _, v in axes]):
            c2 = dict(cfg)
            for (k, _), v in zip(axes, combo):
                c2[k] = float(v)
            r = simulate(c2, plant, track, args.t_max, record=False)
            rows.append((combo, r))
            label = "  ".join(f"{k}={v:.3f}" for (k, _), v in zip(axes, combo))
            print(f"{label}   {summary(r, c2)}")
        ok = [x for x in rows if x[1].outcome == "finished"]
        print("\nBest (finished, sorted by lap time, then deviation):")
        ok.sort(key=lambda x: (round(x[1].lap_time, 2), x[1].max_dev_mm))
        for combo, r in ok[:5]:
            print("  " + "  ".join(f"{k}={v:.3f}" for (k, _), v in zip(axes, combo))
                  + f"   lap={r.lap_time:.2f}s  max_dev={r.max_dev_mm:.1f}mm")
        if not ok:
            print("  none finished - lower TUNE_BASE_SPEED or widen the ranges")
        return

    res = simulate(cfg, plant, track, args.t_max)
    print(summary(res, cfg))
    plot(res, track, cfg, args.out)
    if args.animate:
        animate(res, track, cfg)


if __name__ == "__main__":
    main()
