# Extending the robot

The code is layered so new features plug in without touching the line follower:

```
 app.c        timing (2 ms tick)
   └ robot.c  state machine: WHO is in control right now
        ├ line_follow.c   behaviour: follow the line      (pure C)
        ├ obstacle.c      behaviour: detect + avoid       (stub today)
        └ ...your next behaviour
 drivers: line_sensor.c  motor.c  buttons.c  leds.c   (+ tof.c, oled.c later)
```

**Rules that keep it extendable**

1. **Behaviours are pure C.** They take sensor data in and return a `motor_cmd_t`. No HAL calls, so they run in the simulator and in Webots.
2. **Drivers never block.** Nothing waits in a `while` or calls `HAL_Delay` inside the 2 ms loop. Slow devices (I2C ToF, OLED) are polled with state machines or interrupt/DMA transfers.
3. **New numbers go in `app_config.h`**, and into `g_tune` if you want to tune them live.
4. **New modes are new states in `robot.c`.**

---

## 1. Obstacle avoidance with the 2× ToF (I2C1, XSHUT on PE0/PE1)

The hooks already exist: `FEATURE_OBSTACLE_AVOIDANCE`, `ROBOT_AVOIDING`, and `obstacle.c` with empty functions.

### a) ToF driver (`tof.c`, HAL side)
- At boot: both XSHUT low → release XSHUT1 → set sensor 1 to address `0x30` → release XSHUT2 → sensor 2 keeps the default `0x29`.
- Start **continuous ranging**.
- `tof_poll()` every ~20 ms: check "data ready", then read the result. Use `HAL_I2C_Mem_Read_IT/DMA`, or at 400 kHz accept ~0.3 ms of blocking reads.
- For VL53L0X/VL53L1X, ST's "ULD" (ultra-lite driver) is the smallest official option.

### b) Detection (`obstacle.c`, pure C)
```c
int obstacle_detected(void) {
    /* front distance below threshold for N samples in a row = real, not noise */
    return s_close_count >= OBST_CONFIRM_SAMPLES;
}
```
New `app_config.h` entries: `OBST_DIST_MM 120`, `OBST_CONFIRM_SAMPLES 3`.

### c) Avoidance manoeuvre (`avoidance_step`, pure C)
A small internal state machine. The classic "go around the box" looks like this:

| Phase | Motor command | Ends when |
|---|---|---|
| TURN_OUT | pivot right | turned ~90° (time-based, or side ToF sees the box) |
| PASS | arc left around the box | timer, or side distance ≥ threshold |
| RETURN | curve back toward the line | `rd->on_line` → return 1 |

Without wheel encoders the turns are time-based, so tune the times in the simulator first. **Encoders would be the single biggest upgrade** for repeatable manoeuvres. If you have spare timer pins, a TIMx in encoder mode per wheel is the right way.

### d) Switch it on
`#define FEATURE_OBSTACLE_AVOIDANCE 1`. The `ROBOT_RUNNING` case already checks `obstacle_detected()` and jumps to `ROBOT_AVOIDING`.

### e) Analog OBS1..OBS4
Add them as extra ADC2 ranks (4–7) and raise `ADC2_CHANNELS` to `7`. `line_sensor_read_raw()` already only copies the first 3 ADC2 values, so add an `obs_read_raw()` that reads ranks 4..7. If your package only has **PC2_C/PC3_C**, those go to **ADC3**. On H743/H753, ADC3 is served by the **BDMA**, which can only reach SRAM4 (`RAM_D3`, 0x3800_0000), so its buffer needs its own linker section there. On H723/H733, CubeMX lets ADC3 use DMA1/DMA2 like the others. The simplest option: read OBS3/OBS4 with ADC3 in polling mode every 10–20 ms. For the next board revision, consider moving them to ADC1/2-capable pins.

---

## 2. OLED on I2C4

- Driver: an SSD1306/SH1106 library with a framebuffer in RAM.
- **Never draw from the control loop synchronously.** Update the framebuffer at ~10 Hz and send it with `HAL_I2C_Mem_Write_DMA`. A full 128×64 frame takes ~25 ms at 400 kHz, which would wreck a blocking 2 ms loop.
- Useful screens: state, battery, Kp/Kd/base, calibration bars for the 10 sensors.
- With the OLED plus the two keys you can build an on-robot menu (KEY1 = next, KEY2 = change). Keep KEY2 = stop while **running**.

---

## 3. Wireless live tuning (UART / Bluetooth)

Add a USART (e.g. an HC-05/HM-10 module), receive with DMA into a ring buffer, and parse lines like:
```
kp 1.25
kd 0.045
base 0.6
get
```
Each command writes the matching `g_tune` field. Stream `g_telem` back at 50 Hz as CSV and plot it with any serial plotter.

---

## 4. Store calibration and tuning in flash

The H7 erases flash in 128 KB sectors. Reserve the **last sector** (shrink FLASH in the linker script by 128 KB), then write a struct `{magic, version, line_cal_t, tuning_t, crc}` there after calibration, or with a long KEY2 press. Load it in `app_init()` when the magic and CRC are valid.

---

## 5. Other common upgrades

| Feature | Where |
|---|---|
| Wheel encoders → speed PID per wheel, real turn angles | new `encoder.c`, inner speed loop in `motor.c` |
| Battery voltage compensation (`duty × Vnominal / Vbatt`) | `motor.c` + one ADC channel |
| Track markers (start/stop line, side marks) | detect in `line_logic.c` (`crossing`, outer sensors), act in `robot.c` |
| Speed profiles / "learn the track on lap 1, go faster on lap 2" | needs encoders; record curvature vs distance |
| Gap / dashed line handling | raise `LINE_LOST_TIMEOUT_MS` and add "drive straight for X ms" before pivoting |

## Adding a new state: checklist
1. Add it to `robot_state_t` in `robot.h`.
2. Add a `case` in `robot_step()`. Remember KEY2 is already handled above the switch.
3. Choose its LED pattern and document it in the README table.
4. If it moves the robot, write the logic as a pure-C behaviour and test it in the simulator.
