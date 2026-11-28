# PID tuning

## What the numbers mean

- **Error** = line position, normalised: `−1` = line under LNF1 (far left), `0` = centred, `+1` = under LNF10 (far right). Because the error is normalised, **gains don't change if you change sensor count or ADC resolution**.
- **Steer** = PID output, in duty fraction. `left = base + steer`, `right = base − steer`.
- With `Kp = 1.0`, a full-scale error makes a full-duty difference between the wheels.

## Parameters (`app_config.h`, all live-tunable through `g_tune`)

| Parameter | Typical | Effect when you increase it |
|---|---|---|
| `TUNE_KP` | 0.5 – 2.0 | Turns harder toward the line. Too high → zig-zag on straights |
| `TUNE_KD` | 0.01 – 0.08 | Damps the zig-zag and reacts early in curves. Too high → nervous, jittery motors (it amplifies sensor noise) |
| `TUNE_KI` | 0 – 0.5 | Removes a constant offset on long curves. **Usually leave at 0** |
| `TUNE_D_FILTER_TAU_S` | 0.002 – 0.01 | Smooths the D term. Higher = less jitter, but more lag |
| `TUNE_I_LIMIT` | 0.1 – 0.3 | Caps the I term so it can't wind up |
| `TUNE_STEER_LIMIT` | 1.0 – 1.5 | Caps the total steering command |
| `TUNE_BASE_SPEED` | 0.3 – 0.9 | Speed on straights |
| `TUNE_MAX_SPEED` | 1.0 | Upper wheel limit |
| `TUNE_MIN_SPEED` | −0.5 – 0 | Lets the inner wheel reverse in sharp turns. 0 = no reversing |
| `TUNE_CURVE_SLOWDOWN` | 0 – 0.8 | Brakes in curves: `base × (1 − k·|error|)` |
| `TUNE_CURVE_MIN_BASE` | 0.15 – 0.3 | Floor for the slowed-down base speed |
| `TUNE_ACCEL_PER_S` | 1 – 5 | Soft start: how fast the base speed ramps up (per second) |
| `TUNE_LOST_SPIN_SPEED` | 0.25 – 0.5 | Pivot speed while searching for a lost line (90° corners) |
| `LINE_GAP_MAX_MS` | 150 – 300 | How long to keep driving blind through a gap in the line. About gap length ÷ speed, plus 50 %. Too long overshoots gaps on bends. 0 = off |
| `LINE_GAP_CENTER_MAX` | 0.25 – 0.5 | The line counts as a gap only if it vanished within this distance of the centre. Wider than this means a sharp corner, so the robot pivots |
| `MOTOR_DEADBAND` | 0.04 – 0.12 | Duty that just overcomes friction (measure it, see BRINGUP §7) |

## Procedure

Do this in the **simulator first** (`python sim/lf_sim.py ...`), then repeat on the real track starting from the simulator's values.

1. **Start slow and P-only.** `TUNE_BASE_SPEED 0.30`, `TUNE_KI 0`, `TUNE_KD 0`, `TUNE_CURVE_SLOWDOWN 0`.
2. **Raise Kp** in steps of ~0.2 until the robot gets through every curve. Keep going until it starts to **oscillate** on straights, then back off ~20 %.
3. **Add Kd** in steps of ~0.01 until the oscillation is gone. If the motors start buzzing or jittering, raise `TUNE_D_FILTER_TAU_S` a bit or lower Kd.
4. **Raise base speed** by 0.05 at a time. After each step, re-check: if it oscillates, add a little Kd. If it runs wide in curves, add Kp or `TUNE_CURVE_SLOWDOWN`.
5. **Sharp corners / 90° turns:** allow reversing (`TUNE_MIN_SPEED −0.3…−0.5`) and use `TUNE_CURVE_SLOWDOWN`. For true 90° corners the line-lost pivot does the work, so tune `TUNE_LOST_SPIN_SPEED`.
6. **Ki only if needed:** if the robot holds a constant offset on a long, even curve, add a small Ki (0.05…0.2).
7. Copy the final values back into `app_config.h` so they survive a reflash.

### Symptom → fix

| What you see | Try |
|---|---|
| Zig-zag on straights, gets worse with speed | ↑ Kd, or ↓ Kp |
| Runs wide and loses the line in curves | ↑ Kp, ↑ `CURVE_SLOWDOWN`, ↓ `MIN_SPEED` (more negative) |
| Motors whine or jitter, robot is "nervous" | ↓ Kd, ↑ `D_FILTER_TAU_S`, check sensor wiring/caps |
| Slow, lazy correction even at low speed | ↑ Kp, check `MOTOR_DEADBAND` |
| Wheelie or slip at the start | ↓ `ACCEL_PER_S` |
| Stops at 90° corners | ↑ `LINE_LOST_TIMEOUT_MS`, ↑ `LOST_SPIN_SPEED` |
| Stops at crossings | lower `LINE_CROSSING_COUNT` |
| Turns around at a gap in the line | ↑ `LINE_GAP_MAX_MS` (gap too long for the time), ↑ `LINE_GAP_CENTER_MAX` |
| Overshoots gaps on bends, pivots the wrong way | ↓ `LINE_GAP_MAX_MS` |
| Drives off at 90° corners instead of pivoting | ↓ `LINE_GAP_CENTER_MAX` |

## Live tuning (no reflashing)

### STM32CubeIDE Live Expressions
Start a debug session and add `g_tune`. You can edit any field while the robot runs, and it applies on the next 2 ms tick. Changes are lost on reset, so write good values back into `app_config.h`.

### STM32CubeMonitor (free, recommended for plotting)
STM32CubeMonitor reads and writes RAM variables over the ST-LINK while the program runs, and plots them live.
1. Import the `.elf` from your build.
2. Plot `g_telem.position`, `g_telem.steer`, `g_telem.left`, `g_telem.right` at ~100 Hz.
3. Add writeable widgets for `g_tune.kp`, `g_tune.kd`, `g_tune.base_speed`.
You now have a tuning dashboard with sliders and graphs.

### Later: Bluetooth / UART tuning
See EXTENDING.md: a small UART command parser (`kp 1.2`) writing into `g_tune` lets you tune without a cable while the robot drives.

## Finding gains automatically in the simulator

```bash
python sim/lf_sim.py --track competition \
    --sweep TUNE_KP=0.5:1.7:7 TUNE_KD=0.01:0.07:7 TUNE_BASE_SPEED=0.45:0.65:3
```
This prints every combination and the five fastest that finished. Simulated values are a **starting point**. The real robot always needs a final pass, because tyre grip, battery voltage and line contrast differ from the model.
