# Simulation

## Which software to use

| Tool | Cost | Good for | Effort | Verdict |
|---|---|---|---|---|
| **Included `sim/lf_sim.py`** | free | PID + speed tuning, parameter sweeps, your own track images | none, ready to use | ⭐ **Start here.** Runs the *same* control logic as the firmware |
| **Webots** (Cyberbotics) | free, open source | 3D physics, wheel slip, **obstacle avoidance with distance/ToF sensors**, nice visuals | medium: build the robot model once | ⭐ **Use this when you add obstacles.** Controllers are written in C, so the firmware's pure-C files compile in unchanged |
| MATLAB / Simulink | license (often free via your university) | Control-theory analysis (root locus, Bode), block diagrams | medium | Good if your school uses MATLAB. FEI STU publishes a line-following robot model for the Road2FEI competition on MATLAB File Exchange |
| CoppeliaSim | free edu license | Similar to Webots | medium | Fine alternative, but Webots is easier for C code |
| Gazebo + ROS 2 | free | Large robots, ROS stacks | high | Overkill for this robot |

**Recommendation:** use `lf_sim.py` now for the line follower and PID. Move to **Webots** when you start the obstacle-avoidance and ToF work, because that's where real 3D geometry and sensor rays matter.

---

## Included simulator: `sim/lf_sim.py`

### What it does
- Reads **every number from `firmware/App/Inc/app_config.h`**, so there's nothing to copy by hand.
- Runs a line-by-line Python port of `line_logic.c`, `pid.c`, `line_follow.c` and the motor deadband compensation, at the firmware's 2 ms rate. `tools/check_equivalence.py` compiles the real C code and checks the port matches.
- Simulates 10 analog sensors (spot blur + noise), motor time constant, friction/deadband, optional latency, and differential-drive motion.

### What it does NOT simulate
Tyre slip, weight transfer, battery sag, the ADC's own timing. Expect the real robot to need slightly lower speed or slightly more Kd than the sim.

### Install
```bash
pip install numpy matplotlib pillow
```

### Run
```bash
cd sim
python lf_sim.py                                  # 'competition' track, saves sim_result.png
python lf_sim.py --track sharp                    # 90° corners + hairpin
python lf_sim.py --track zigzag --animate         # watch it drive
python lf_sim.py --set TUNE_KP=1.3 TUNE_KD=0.05   # try values without editing the header
```
Built-in tracks: `oval`, `competition` (includes a crossing), `sharp`, `zigzag`.

![example output](img/example_sim.png)

Output: a path plot coloured by speed, line position over time, motor commands and speed, plus a one-line summary:
```
outcome=finished   progress= 98.8%  lap= 10.15s  max_dev= 14.7mm  mean|err|=0.059
```
`max_dev` is how far the axle got from the line centre. The sim stops with `left the track` beyond 80 mm.

### Parameter sweep (automatic tuning)
```bash
python lf_sim.py --sweep TUNE_KP=0.5:1.7:7 TUNE_KD=0.01:0.07:7 TUNE_BASE_SPEED=0.45:0.65:3
```
`start:stop:count` for each parameter, any parameter from `app_config.h`. It prints the five fastest runs that finished. Each run takes ~0.2 s.

### Your own track
Draw the track as an image: **dark line on a white background**, at a known scale. 2 mm per pixel is a good choice, so a 19 mm line is ~10 px wide. Then:
```bash
python lf_sim.py --image tracks/example_track.png --mm-per-px 2 --start 2780 1000 -92
```
`--start X_mm Y_mm heading_deg`, with Y measured **from the bottom** of the image and heading 0° = pointing right, 90° = pointing up. Image tracks have no lap timing; the sim reports whether the robot kept the line for `--t-max` seconds.

### A real competition track (Istrobot 2026 example)

Official track drawings have titles, logos, legends, numbered markers and coloured segments. `prepare_track.py` turns them into a plain black-on-white track:

- keeps black **and** blue/red line segments (reflectance sensors see those as dark);
- drops light colours (yellow curtain, orange brick, grey labels);
- `--erase x0,y0,x1,y1` paints a rectangle white (text, logos, legend);
- `--draw x0,y0,x1,y1` draws a line segment, e.g. through an obstacle sitting on the line.

Coordinates are image pixels, measured in any image editor (y goes down).

```bash
cd sim
python prepare_track.py tracks/istrobot_2026_original.png tracks/istrobot_2026.png     --erase 815,60,1205,120 1205,25,1470,72 405,215,625,320 25,1370,140,1465 868,272,995,395     --draw 860,250,985,395 152,275,152,320
python lf_sim.py --image tracks/istrobot_2026.png --mm-per-px 1.6 --start 2157 2126 -90 --t-max 25
```

- **Scale:** the line is ~12 px wide in the 1500 px drawing. Assuming a 19 mm line gives 1.6 mm/px (≈2.4 m field). If you know the real field width, use `width_mm / 1500`.
- **Start:** the free line end at the top right, heading down. The course ends in the teardrop loop, which the robot reaches after ~20 s at the default speed. After that it follows the loop back and drives the course in reverse.
- **Brick and curtain:** the sim has no obstacles, so the line is drawn through the brick. The curtain is above the floor, so it is ignored.
- **Gaps:** the white boxes over the line are gaps. The firmware's gap rule (`LINE_GAP_MAX_MS`, `LINE_GAP_CENTER_MAX`) drives through the straight ones. On the gaps that sit on a bend (top of C, E, F), the robot overshoots and finds the line again with the pivot search, which costs a fraction of a second each.
- `tracks/istrobot_2026_no_gaps.png` is the same track with the gaps filled in, useful for tuning the PID on its own.

Image tracks have no lap timing, and `ran ... without losing the line` only means the robot never hit `LINE_LOST_TIMEOUT_MS`. **Always look at the path plot** to see how far it actually got.

### Match the model to your robot
These are in the `Plant` class or available as CLI flags. Measure them once:

| Parameter | Flag | How to measure |
|---|---|---|
| `v_max` | `--v-max` | Drive straight at duty 0.5 for 1 m, time it: `v_max ≈ 1 m / t / 0.5` (minus deadband) |
| `tau` | `--tau` | Time from standstill to ~63 % of final speed. Slow-motion phone video works. 20–50 ms is typical for small DC gear motors |
| `friction` | `--friction` | Same as `MOTOR_DEADBAND` |
| sensor geometry | `SENSOR_PITCH_MM`, `SENSOR_FORWARD_MM`, `WHEEL_BASE_MM` in `app_config.h` | Ruler. **`SENSOR_FORWARD_MM` matters a lot**: a sensor bar further forward makes the robot more stable |
| latency | `--latency-ms` | Leave 0; raise it to check how robust your gains are |

### After changing firmware logic
If you edit `line_logic.c`, `pid.c` or `line_follow.c`, update the matching Python class and run:
```bash
python tools/check_equivalence.py      # needs gcc on your PC
```

---

## Webots (for later, with obstacles)

1. Install Webots (free) from cyberbotics.com.
2. Build the robot: a `Robot` with two `HingeJoint` + `RotationalMotor` wheels, 10 ground-facing `DistanceSensor`s of type `"infra-red"` in a row (or `Camera`-based sampling), and two forward `DistanceSensor`s of type `"laser"` as the ToF stand-ins.
3. Floor: a `RectangleArena` with your track PNG as the floor texture.
4. Controller in C, reusing the firmware's pure-C files unchanged:

```c
/* controllers/asfalt/asfalt.c  - add ../../firmware/App/Src/{line_logic,pid,line_follow,tuning}.c
   and ../../firmware/App/Inc to the controller Makefile */
#include <math.h>
#include <stdio.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include "line_follow.h"

int main(void) {
  wb_robot_init();
  int ms = CONTROL_PERIOD_MS;                       /* basicTimeStep must divide this */
  WbDeviceTag ls[10], ml = wb_robot_get_device("left motor"),
                      mr = wb_robot_get_device("right motor");
  char n[8];
  for (int i = 0; i < 10; i++) { sprintf(n, "ls%d", i); ls[i] = wb_robot_get_device(n);
                                 wb_distance_sensor_enable(ls[i], ms); }
  wb_motor_set_position(ml, INFINITY); wb_motor_set_position(mr, INFINITY);

  tuning_load_defaults();
  line_cal_t cal; line_cal_defaults(&cal);   /* or calibrate from the sensor range */
  line_follow_t lf; lf_reset(&lf);
  const double WMAX = 30.0;                  /* rad/s at duty 1.0 */

  while (wb_robot_step(ms) != -1) {
    uint16_t raw[10];
    for (int i = 0; i < 10; i++)              /* scale Webots value -> 16-bit "ADC" */
      raw[i] = (uint16_t)(wb_distance_sensor_get_value(ls[i]) * 65535.0 / 1000.0);
    line_reading_t rd; motor_cmd_t c;
    line_process(&cal, raw, &rd);
    if (lf_step(&lf, &rd, &g_tune, ms / 1000.0f, &c) == LF_LOST) c.left = c.right = 0;
    wb_motor_set_velocity(ml, c.left * WMAX);
    wb_motor_set_velocity(mr, c.right * WMAX);
  }
  wb_robot_cleanup();
  return 0;
}
```
The same pattern works for `obstacle.c` once it's written in the same HAL-free style (see EXTENDING.md).
