/**
 * @file    tuning.h
 * @brief   Live-tunable parameters and telemetry.
 *
 * g_tune is filled from app_config.h at boot. While the robot runs you can
 * change any field from STM32CubeIDE "Live Expressions" or STM32CubeMonitor
 * and the next control tick uses the new value - no reflashing.
 *
 * g_telem is written every control tick; plot it in CubeMonitor.
 */
#ifndef TUNING_H
#define TUNING_H

#include <stdint.h>

typedef struct {
    /* PID */
    float kp, ki, kd;
    float d_filter_tau_s;
    float i_limit;
    float steer_limit;
    /* speeds */
    float base_speed;
    float max_speed;
    float min_speed;
    float curve_slowdown;
    float curve_min_base;
    float accel_per_s;
    float lost_spin_speed;
    float motor_deadband;
} tuning_t;

typedef struct {
    uint32_t tick_ms;
    uint32_t loop_us;       /* time spent in last control step           */
    float    position;      /* -1 .. +1                                  */
    float    steer;         /* PID output                                */
    float    base;          /* base speed after slowdown / ramp          */
    float    left;          /* final left command  -1 .. +1              */
    float    right;         /* final right command -1 .. +1              */
    uint16_t line[10];      /* normalised sensor values 0..1000          */
    uint8_t  on_line;
    uint8_t  state;         /* robot_state_t                             */
} telemetry_t;

extern volatile tuning_t    g_tune;
extern volatile telemetry_t g_telem;

void tuning_load_defaults(void);

#endif /* TUNING_H */
