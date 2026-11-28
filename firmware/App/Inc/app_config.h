/**
 * @file    app_config.h
 * @brief   ASFALT V2 - every tunable number in ONE place.
 *
 * Rules for this file:
 *   - Only plain `#define NAME value` lines for numbers. The Python simulator
 *     (sim/lf_sim.py) parses this file, so the sim and the robot always use
 *     the same values. Keep one define per line, no expressions.
 *   - Values marked [LIVE] are copied into g_tune at boot and can also be
 *     changed while the robot runs (debugger Live Expressions / CubeMonitor).
 *   - Speeds are fractions of full PWM duty: 0.0 = stopped, 1.0 = 100 %.
 *     Negative = reverse.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ======================================================================== */
/*  1. PID gains  [LIVE]                                                    */
/*  Error is the line position normalised to -1.0 ... +1.0                  */
/*  (-1 = line under LNF1 end, +1 = line under LNF10 end, 0 = centred).    */
/*  Output is a steering term in duty fraction added to one wheel and       */
/*  subtracted from the other.                                              */
/* ======================================================================== */
#define TUNE_KP                     0.90f   /* duty per unit of error        */
#define TUNE_KI                     0.00f   /* duty per (error * s)          */
#define TUNE_KD                     0.035f  /* duty per (error / s)          */
#define TUNE_D_FILTER_TAU_S         0.004f  /* derivative low-pass, seconds  */
#define TUNE_I_LIMIT                0.20f   /* max |integral term|           */
#define TUNE_STEER_LIMIT            1.20f   /* max |PID output|              */

/* ======================================================================== */
/*  2. Speeds  [LIVE]                                                       */
/* ======================================================================== */
#define TUNE_BASE_SPEED             0.45f   /* cruise speed on straights     */
#define TUNE_MAX_SPEED              1.00f   /* clamp for each wheel          */
#define TUNE_MIN_SPEED             -0.40f   /* allow inner wheel to reverse  */
#define TUNE_CURVE_SLOWDOWN         0.50f   /* base *= 1 - k*|error|         */
#define TUNE_CURVE_MIN_BASE         0.20f   /* never slow base below this    */
#define TUNE_ACCEL_PER_S            1.50f   /* soft-start ramp of base speed */
#define TUNE_LOST_SPIN_SPEED        0.35f   /* pivot speed when line is lost */

/* ======================================================================== */
/*  3. Motors                                                               */
/* ======================================================================== */
#define MOTOR_DEADBAND              0.06f   /* min duty that makes wheel turn*/
#define MOTOR_LEFT_INVERT           0       /* 1 = flip left motor direction */
#define MOTOR_RIGHT_INVERT          0       /* 1 = flip right motor direction*/
#define MOTOR_SLOW_DECAY            1       /* 1 = slow decay (DRV8833 style:*/
                                            /*  one pin HIGH, other PWM)     */
                                            /* 0 = fast decay (PWM / LOW)    */

/* ======================================================================== */
/*  4. Line sensors                                                         */
/* ======================================================================== */
#define LINE_SENSOR_COUNT           10
#define LINE_SENSOR_REVERSED        0       /* 1 if LNF10 is on the LEFT     */
#define LINE_GIVES_HIGH_ADC         1       /* 1 = darker line -> higher ADC */
#define LINE_NOISE_FLOOR            80      /* 0..1000, ignore below this    */
#define LINE_DETECT_SUM             300     /* sum of 0..1000 values => line */
#define LINE_CROSSING_COUNT         8       /* >= this many active => cross  */
#define LINE_ACTIVE_LEVEL           500     /* value counted as "active"     */
#define LINE_LOST_TIMEOUT_MS        600     /* lost this long => stop        */
                                            /* (counted after any gap time)  */

/* Gaps (interrupted line): if the line vanishes while it was roughly     */
/* centred, keep driving at the current speed and the recent average     */
/* steering (straight on a straight, same arc on a curve) instead of     */
/* pivoting.                                                             */
/* Set LINE_GAP_MAX_MS to 0 to turn this off.                            */
#define LINE_GAP_MAX_MS             200     /* drive blind at most this long */
#define LINE_GAP_CENTER_MAX         0.35f   /* |position| at loss <= this    */
                                            /* => gap, else => sharp corner  */
#define LINE_GAP_STEER_TAU_MS       40      /* steering average for gaps     */

/* Default calibration used before you calibrate (16-bit ADC on the H7).   */
#define LINE_DEFAULT_MIN            4000
#define LINE_DEFAULT_MAX            50000

/* Physical layout (used by the simulator and docs, not by the firmware).  */
#define SENSOR_PITCH_MM             8.0f    /* distance between sensors      */
#define SENSOR_FORWARD_MM           70.0f   /* sensor bar ahead of axle      */
#define WHEEL_BASE_MM               110.0f  /* centre-to-centre of wheels    */

/* ======================================================================== */
/*  5. Timing / UI                                                          */
/* ======================================================================== */
#define CONTROL_PERIOD_MS           2       /* 500 Hz control loop           */
#define BUTTON_DEBOUNCE_MS          20
#define BUTTON_LONG_PRESS_MS        1000    /* key1 hold => calibrate        */
#define START_DELAY_MS              800     /* after key1, before moving     */
#define CALIBRATION_TIME_MS         3000    /* sweep robot over line by hand */
#define LED_ACTIVE_HIGH             1

/* ======================================================================== */
/*  6. Feature switches (future)                                            */
/* ======================================================================== */
#define FEATURE_OBSTACLE_AVOIDANCE  0       /* ToF/OBS sensors, see EXTENDING*/
#define FEATURE_OLED                0

/* ======================================================================== */
/*  7. ADC buffer layout (must match CubeMX "Rank" order!)                  */
/*  ADC1 ranks 1..7  = LNF1..LNF7                                           */
/*  ADC2 ranks 1..3  = LNF8..LNF10   (OBS1..OBS4 can be appended later)     */
/* ======================================================================== */
#define ADC1_CHANNELS               7
#define ADC2_CHANNELS               3
#define ADC_USE_TIM6_TRIGGER        1       /* 1 = TIM6 TRGO starts each scan*/
                                            /* 0 = ADC continuous mode       */
#define ADC_BUF_IN_DMA_SECTION      0       /* 1 = put buffers in .dma_buffer*/
                                            /* (see CUBEMX_SETUP.md, step 4) */

#endif /* APP_CONFIG_H */
