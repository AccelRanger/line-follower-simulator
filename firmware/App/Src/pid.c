#include "pid.h"

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

void pid_reset(pid_t *pid)
{
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
    pid->d_filtered = 0.0f;
    pid->p_term = pid->i_term = pid->d_term = 0.0f;
    pid->primed = 0;
}

float pid_update(pid_t *pid, const pid_gains_t *g, float error, float dt_s)
{
    if (dt_s <= 0.0f) {
        return 0.0f;
    }

    /* P */
    float p = g->kp * error;

    /* D (on error; set-point is constant 0, so no derivative kick) */
    float d_raw = 0.0f;
    if (pid->primed) {
        d_raw = (error - pid->prev_error) / dt_s;
    }
    float alpha = (g->d_tau_s > 0.0f) ? (g->d_tau_s / (g->d_tau_s + dt_s)) : 0.0f;
    pid->d_filtered = alpha * pid->d_filtered + (1.0f - alpha) * d_raw;
    float d = g->kd * pid->d_filtered;

    /* I with conditional integration (anti-windup) */
    float i_candidate = pid->integral + g->ki * error * dt_s;
    i_candidate = clampf(i_candidate, -g->i_limit, g->i_limit);

    float out_unsat = p + i_candidate + d;
    int saturating_same_dir =
        (out_unsat >  g->out_limit && error > 0.0f) ||
        (out_unsat < -g->out_limit && error < 0.0f);
    if (!saturating_same_dir) {
        pid->integral = i_candidate;
    }

    float out = clampf(p + pid->integral + d, -g->out_limit, g->out_limit);

    pid->prev_error = error;
    pid->primed     = 1;
    pid->p_term = p;
    pid->i_term = pid->integral;
    pid->d_term = d;
    return out;
}
