# Line Follower Simulator

A fast, firmware-accurate simulator for PID line-following robots, together with the STM32H7 firmware it was built for (the **ASFALT V2** board: 10-sensor analog bar, two DC motors, two buttons, three LEDs).

The idea is simple: **the simulator runs the same control code as the robot, with the same numbers.** You tune on your PC in seconds instead of guessing on the track, then flash the result and it behaves the way the sim showed.

![Simulator output: path coloured by speed, line position, motor commands](docs/img/example_sim.png)

```
outcome=finished   progress= 98.8%  lap= 10.15s  max_dev= 14.7mm  mean|err|=0.059
```

---

## Why this exists

Tuning a line follower on the real track is slow. Every change means editing code, flashing, putting the robot down, watching it fly off a corner, and trying again. Most generic simulators don't help much either, because they run *their own* controller rather than yours. So whatever you tune in them doesn't carry over.

This project fixes both problems:

1. **One source of truth.** Every tunable number (PID gains, speeds, sensor thresholds, geometry, loop rate) lives in [`firmware/App/Inc/app_config.h`](firmware/App/Inc/app_config.h). The simulator **parses that header directly**, so there is nothing to copy across.
2. **Same logic, proven.** The decision-making firmware files (`line_logic.c`, `pid.c`, `line_follow.c`) are pure C with no hardware calls. The simulator contains a line-by-line Python port of them, and [`tools/check_equivalence.py`](tools/check_equivalence.py) compiles the real C code and checks that both give the same output within 0.001 over 20,000+ random steps.
3. **Realistic enough to matter.** It models analog sensor blur and noise, motor lag, deadband and friction, optional latency and differential-drive motion, and runs at the firmware's real 2 ms (500 Hz) control rate.

---

## How it works

### The simulation loop

Each 2 ms control tick, the simulator does what the robot does:

```
┌──────────────┐   raw[10]   ┌──────────────┐  position  ┌─────────┐  steer  ┌──────────────┐
│ Track image  │ ──────────▶ │ line_logic   │ ─────────▶ │  PID    │ ──────▶ │ line_follow  │
│ + sensor bar │  (blur +    │ calibrate,   │  −1 … +1   │ pid.c   │         │ speed, curve │
│   geometry   │   noise)    │ normalise,   │            └─────────┘         │ slowdown,    │
└──────────────┘             │ weighted avg │                                │ lost-line    │
       ▲                     └──────────────┘                                └──────┬───────┘
       │                                                                  left/right│duty
       │            ┌───────────────────────────────────────────────┐               ▼
       └─────────── │ Physics (0.5 ms substeps): motor lag (tau),    │ ◀──── deadband comp
         new pose   │ friction, v_max, differential-drive kinematics │       (motor.c)
                    └───────────────────────────────────────────────┘
```

1. **Sensors.** The track is a greyscale image (line = 1, floor = 0) blurred to match the sensor's spot size. For each of the 10 sensors, the simulator works out where it sits in the world (from `SENSOR_PITCH_MM` and `SENSOR_FORWARD_MM`), samples the image with bilinear interpolation, adds Gaussian noise and converts the result to a 16-bit "ADC" value.
2. **Line logic** (port of `line_logic.c`). Calibrate each sensor to 0–1000, drop values below the noise floor, compute the weighted line position from −1 to +1, and detect "on line", "line lost" and "crossing" (most sensors black at once).
3. **PID** (port of `pid.c`). Proportional, integral with anti-windup limit, and a low-pass-filtered derivative, all producing a steering term.
4. **Line follower** (port of `line_follow.c`). Base speed is reduced in curves (`CURVE_SLOWDOWN`) and ramped on start (`ACCEL_PER_S`). Left = base + steer, right = base − steer, clamped so the turn is kept. If the line disappears while it was roughly centred, it's treated as a **gap**: the robot keeps its speed and recent average steering for up to `LINE_GAP_MAX_MS`. Otherwise, or if the gap lasts too long, the robot pivots toward the side it last saw the line. If the line is still missing after `LINE_LOST_TIMEOUT_MS`, it stops.
5. **Motors and physics.** Deadband compensation (as in `motor.c`), then a first-order motor model with time constant `tau`, static friction and top speed `v_max`, integrated in 0.5 ms substeps with differential-drive kinematics.
6. **Scoring.** On built-in tracks, the robot's progress along the centreline is tracked. A run ends as `finished`, `left the track` (axle more than 80 mm off the line), `line lost`, or `timeout`.

### Output

- A plot (`sim_result.png`) showing the path coloured by speed, the line position over time, and the motor commands and speed.
- A one-line summary: outcome, % of track completed, lap time, maximum deviation from the line, and mean absolute error.
- An optional live animation (`--animate`).

### What it does *not* model

Tyre slip, weight transfer, battery sag and ADC timing. Expect the real robot to need slightly lower speed or slightly more Kd than the sim suggests.

---

## Quick start

```bash
pip install numpy matplotlib pillow
cd sim
python lf_sim.py
```

That runs the `competition` track with the values in `app_config.h` and saves `sim_result.png`.

### Common commands

```bash
python lf_sim.py --track sharp                     # 90° corners + hairpin
python lf_sim.py --track zigzag --animate          # watch it drive
python lf_sim.py --set TUNE_KP=1.3 TUNE_KD=0.05    # try values without editing the header
python lf_sim.py --latency-ms 4                    # are my gains robust to delay?
python lf_sim.py --v-max 2.0 --tau 0.05            # model a faster, heavier robot
```

### Built-in tracks

| Track | What it tests |
|---|---|
| `oval` | Basic stability on two straights and two 180° turns |
| `competition` (default) | Mixed radii, S-bends, a tight hairpin **and a crossing** |
| `sharp` | 90° corners and a hairpin: the hardest case for lost-line recovery |
| `zigzag` | Rapid alternating curves: tests derivative gain and overshoot |

### Automatic tuning (parameter sweep)

```bash
python lf_sim.py --sweep TUNE_KP=0.5:1.7:7 TUNE_KD=0.01:0.07:7 TUNE_BASE_SPEED=0.45:0.65:3
```

Each parameter takes `start:stop:count`. Any `#define` in `app_config.h` can be swept. Every combination is simulated (about 0.2 s each) and the five fastest runs that finished are printed, ranked by lap time and then deviation.

### Your own track

Draw or photograph the track as an image: **dark line on a light background** at a known scale (2 mm/px works well, so a 19 mm line is about 10 px wide).

```bash
python lf_sim.py --image tracks/example_track.png --mm-per-px 2 --start 2780 1000 -92
```

`--start X_mm Y_mm heading_deg`: Y is measured from the **bottom** of the image, and a heading of 0° points right while 90° points up. Image tracks have no lap timing. The sim reports whether the robot held the line for `--t-max` seconds.

### All options

| Flag | Default | Meaning |
|---|---|---|
| `--track NAME` | `competition` | Built-in track |
| `--image PATH` | | Use a PNG/JPG track instead (needs `--start`) |
| `--mm-per-px N` | `2.0` | Scale of `--image` |
| `--start X Y H` | | Start pose for image tracks (mm, mm, degrees) |
| `--line-width MM` | `19` | Line width for built-in tracks |
| `--set K=V ...` | | Override any `app_config.h` value for this run |
| `--sweep K=a:b:n ...` | | Grid search over one or more parameters |
| `--v-max` | `1.5` | Wheel speed at 100 % duty, m/s |
| `--tau` | `0.035` | Motor time constant, s |
| `--friction` | `0.06` | Duty lost to static friction |
| `--noise` | `0.02` | Sensor noise, fraction of full contrast |
| `--latency-ms` | `0` | Extra sensor-to-motor delay |
| `--t-max` | `40` | Maximum simulated time, s |
| `--out PATH` | `sim_result.png` | Plot output file |
| `--config PATH` | `app_config.h` | Use a different config header |
| `--animate` | off | Show a live animation |

To match the model to your own robot (measuring `v_max`, `tau` and sensor geometry), see [docs/SIMULATION.md](docs/SIMULATION.md).

---

## Use cases

**PID tuning before touching hardware.** Find a stable Kp/Kd pair and a safe base speed on the PC, then fine-tune the last few percent on the real track. Works hand in hand with [docs/PID_TUNING.md](docs/PID_TUNING.md).

**Finding the speed limit.** Sweep `TUNE_BASE_SPEED` and `TUNE_CURVE_SLOWDOWN` to find the fastest settings that still finish. Do this per track before a competition.

**Testing a specific competition track.** Load the official layout with `--image` and check your settings hold the line all the way round, gaps included. [`sim/prepare_track.py`](sim/prepare_track.py) cleans a track drawing first (removes text and logos, keeps blue and red line segments, draws the line through obstacles). [docs/SIMULATION.md](docs/SIMULATION.md) walks through the Istrobot 2026 track as an example.

**Robustness checks.** Add latency, raise sensor noise, increase motor lag, or lower `v_max` (for a weak battery). Good gains should survive all of them. If they only work at exactly the default values, they won't work on the real robot.

**Hardware design decisions.** Change `SENSOR_FORWARD_MM`, `SENSOR_PITCH_MM`, `WHEEL_BASE_MM` or the sensor count to see how a different chassis or sensor bar would perform *before* you build it. Moving the sensor bar further forward, for example, makes a robot noticeably more stable.

**Developing and regression-testing firmware logic.** Change `line_follow.c` (new lost-line strategy, crossing handling, speed profile), update the Python port, run `tools/check_equivalence.py`, then rerun the tracks to make sure nothing got worse.

**Teaching and learning control.** Watch what P, I and D each do, see overshoot and oscillation live with `--animate`, and connect the maths to real robot behaviour. Suitable for robotics clubs, classes and competition teams.

**Starting point for other robots.** The firmware's behaviour layer is hardware-independent, so the sim and the control code can be adapted to other line followers. Change the config header and geometry, and port the drivers (`motor.c`, `line_sensor.c`) to your MCU.

---

## The firmware (ASFALT V2, STM32H7)

The simulator is only half the project. The other half is complete, production-ready firmware for the robot.

### Control loop

```
every 2 ms (CONTROL_PERIOD_MS):
  raw[10]   ← latest ADC values (DMA, continuously refreshed)
  reading   ← line_process(): calibrate → 0..1000 → weighted position −1..+1
  steer     ← PID(position)
  base      ← BASE_SPEED · (1 − CURVE_SLOWDOWN·|error|), ramped by ACCEL_PER_S
  left      ← base + steer ;  right ← base − steer   (clamped, turn preserved)
  motors    ← deadband-compensated PWM
```

### Controls

| Action | Result |
|---|---|
| **KEY1** short press (idle) | Arm. LED2 blinks fast for 0.8 s (`START_DELAY_MS`) so you can take your hand away, then the robot starts |
| **KEY2** press (any state) | Stop immediately (brake) and go back to idle |
| **KEY1** hold 1 s (idle) | Calibrate for 3 s. Slide the robot sideways across the line by hand |
| **KEY1** after "line lost" | Restart |

### LEDs

| State | LED1 | LED2 | LED3 |
|---|---|---|---|
| Idle | slow heartbeat (1 Hz) | on = line under sensors | off |
| Calibrating | off | off | fast blink |
| Armed (start delay) | off | fast blink | off |
| Running | on | on = tracking line or crossing a gap | on = searching for lost line |
| Line lost (stopped) | off | off | slow blink |
| Fault (ADC/DMA init failed) | all three blink together at 5 Hz | | |

### Getting it onto the robot

1. Set up CubeMX: [docs/CUBEMX_SETUP.md](docs/CUBEMX_SETUP.md)
2. Copy `firmware/App/Inc/*` into `Core/Inc` and `firmware/App/Src/*` into `Core/Src`, then add the three `app_*` calls to `main.c`
3. Work through [docs/BRINGUP.md](docs/BRINGUP.md): sensor order, motor direction, calibration
4. Simulate your settings (above)
5. Tune on the track: [docs/PID_TUNING.md](docs/PID_TUNING.md)

Values marked `[LIVE]` in `app_config.h` are copied into `g_tune` at boot, so they can be changed while the robot runs (debugger Live Expressions or STM32CubeMonitor).

---

## Project layout

```
├── README.md
├── docs/
│   ├── SIMULATION.md          ← simulator in depth, robot model, Webots guide
│   ├── PID_TUNING.md          ← step-by-step tuning procedure
│   ├── BRINGUP.md             ← first power-up checks
│   ├── CUBEMX_SETUP.md        ← CubeMX settings, H7 DMA/cache pitfalls
│   ├── PINOUT.md              ← every pin and what it's used for
│   └── EXTENDING.md           ← obstacle avoidance, ToF, OLED, new states
├── sim/
│   ├── lf_sim.py              ← the simulator (reads app_config.h directly)
│   ├── prepare_track.py       ← cleans a competition track drawing for the sim
│   └── tracks/                ← example tracks, incl. Istrobot 2026
├── tools/
│   ├── check_equivalence.py   ← proves sim logic == firmware logic
│   └── equiv_harness.c        ← C side of that test
└── firmware/App/
    ├── Inc/app_config.h       ← ALL tunable numbers (shared by sim + robot)
    └── Src/
        ├── line_logic.c       ← sensor normalisation + line position   (pure C)
        ├── pid.c              ← generic PID                           (pure C)
        ├── line_follow.c      ← steering + speed logic                (pure C)
        ├── robot.c            ← state machine (idle / run / lost / …)
        ├── app.c              ← app_init() / app_loop() for main.c
        ├── line_sensor.c      ← ADC1/ADC2 + DMA
        ├── motor.c            ← TIM1 PWM, H-bridge
        ├── buttons.c, leds.c, tuning.c
        └── obstacle.c         ← stub, ready for ToF avoidance
```

**Design rule:** files marked *pure C* never touch the HAL. They hold all the decision-making, which is what lets them be simulated exactly, unit-tested on a PC, and reused in Webots.

---

## Verifying the simulator matches the firmware

If you change any of the pure-C logic files, update the matching Python class in `sim/lf_sim.py` and run:

```bash
python tools/check_equivalence.py      # needs gcc on your PATH
```

It compiles the real firmware sources with a small harness, feeds both implementations the same random sensor data (including stretches with no line at all), and fails if any output differs by more than 0.001.

---

## Going further

- **3D physics and obstacles:** [docs/SIMULATION.md](docs/SIMULATION.md) includes a ready-made Webots controller that compiles the firmware's pure-C files unchanged, which is useful once you add ToF sensors and obstacle avoidance.
- **New behaviours:** [docs/EXTENDING.md](docs/EXTENDING.md) shows how to add obstacle avoidance, the OLED and new robot states without touching the line follower.

## Requirements

- **Simulator:** Python 3.9+, `numpy`, `matplotlib`, `pillow`
- **Equivalence check:** the above plus `gcc`
- **Firmware:** STM32CubeIDE / CubeMX, STM32H7 target
