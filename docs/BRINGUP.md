# First power-up checklist

Do these **with the wheels off the ground** (robot on a box) until step 5. Every step uses the debugger's *Live Expressions* (STM32CubeIDE → Run → Debug, then *Window → Show View → Live Expressions*). Add `g_telem` and `g_tune`.

---

### 1. Board boots
- LED1 blinks at 1 Hz → OK, robot is **IDLE**.
- All three LEDs blink fast together → **FAULT**: the ADC/DMA didn't start. This is almost always the DTCM buffer issue, see [CUBEMX_SETUP.md](CUBEMX_SETUP.md), step 4, "H7 pitfall".

### 2. Sensors respond
- Watch `g_telem.line[0..9]`. Move a strip of black tape under the bar.
- Values should rise toward 1000 under the tape and fall toward 0 on white.
- **All values inverted** (high on white) → set `LINE_GIVES_HIGH_ADC 0`.
- **Nothing changes** → check the ADC ranks, the 16-bit resolution, and that TIM6 is started (`ADC_USE_TIM6_TRIGGER`).
- LED2 lights while in IDLE whenever the line is detected. That's a quick check without the debugger.

### 3. Sensor order (left/right)
- Put the tape under the sensor on the **robot's left side** (looking forward).
- `g_telem.position` must be **negative** (≈ −1).
- If it's positive → set `LINE_SENSOR_REVERSED 1`.

### 4. Calibrate
- Hold **KEY1** for 1 s → LED3 blinks fast for 3 s.
- During those 3 s, slide the robot sideways so **every** sensor passes over both the line and the floor.
- If any sensor saw too little contrast, the old calibration is kept. Add `g_line_cal` to Live Expressions to see each sensor's min/max.
- Calibration is in RAM only, so repeat it after each reset. Alternatively, copy the measured min/max into `LINE_DEFAULT_MIN/MAX` (see EXTENDING.md "Store calibration").

### 5. Motor direction
Set `TUNE_KP 0`, `TUNE_KD 0` and `TUNE_BASE_SPEED 0.25`, then press KEY1.
- Both wheels must turn **forward**.
- If one turns backward → set `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT` to `1`.
- If **left and right are swapped** (the "left" motor is physically on the right), swap the channel pairs in `board.h`.
- Press KEY2 to stop.

### 6. Steering direction
Restore `TUNE_KP` (e.g. `0.9`). Wheels in the air, robot running:
- Tape under the **right** sensors → the **left** wheel must speed up (`g_telem.left > g_telem.right`).
- If it's the opposite, step 3 or step 5 is wrong. Don't fix it by making Kp negative.

### 7. Deadband
Wheels on the ground, `TUNE_BASE_SPEED` small. Find the smallest duty where the robot just starts to roll and put it into `MOTOR_DEADBAND` (typically 0.04–0.12). After that, a command of 0.1 really means "slow" instead of "stalled".

### 8. Loop timing
`g_telem.loop_us` should be well below 2000 (expect < 50 µs at 480 MHz).

Now continue with [PID_TUNING.md](PID_TUNING.md).
