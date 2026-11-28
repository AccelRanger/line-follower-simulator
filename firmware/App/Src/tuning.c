#include "tuning.h"
#include "app_config.h"

volatile tuning_t    g_tune;
volatile telemetry_t g_telem;

void tuning_load_defaults(void)
{
    g_tune.kp              = TUNE_KP;
    g_tune.ki              = TUNE_KI;
    g_tune.kd              = TUNE_KD;
    g_tune.d_filter_tau_s  = TUNE_D_FILTER_TAU_S;
    g_tune.i_limit         = TUNE_I_LIMIT;
    g_tune.steer_limit     = TUNE_STEER_LIMIT;

    g_tune.base_speed      = TUNE_BASE_SPEED;
    g_tune.max_speed       = TUNE_MAX_SPEED;
    g_tune.min_speed       = TUNE_MIN_SPEED;
    g_tune.curve_slowdown  = TUNE_CURVE_SLOWDOWN;
    g_tune.curve_min_base  = TUNE_CURVE_MIN_BASE;
    g_tune.accel_per_s     = TUNE_ACCEL_PER_S;
    g_tune.lost_spin_speed = TUNE_LOST_SPIN_SPEED;
    g_tune.motor_deadband  = MOTOR_DEADBAND;
}
