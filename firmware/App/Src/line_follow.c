#include "line_follow.h"
#include "app_config.h"

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static float absf(float v) { return v < 0.0f ? -v : v; }

void lf_reset(line_follow_t *lf)
{
    pid_reset(&lf->pid);
    lf->last_position = 0.0f;
    lf->base          = 0.0f;   /* soft start from standstill */
    lf->steer         = 0.0f;
    lf->lost_s        = 0.0f;
    lf->gap_s         = 0.0f;
    lf->steer_avg     = 0.0f;
    lf->searching     = 0u;
}

/* Keep the left/right difference (= turning) when one wheel would exceed
 * the limits, by shifting both commands together. */
static void fit_into_limits(float *l, float *r, float lo, float hi)
{
    if (*l > hi) { *r -= (*l - hi); *l = hi; }
    if (*r > hi) { *l -= (*r - hi); *r = hi; }
    if (*l < lo) { *l = lo; }
    if (*r < lo) { *r = lo; }
    *l = clampf(*l, lo, hi);
    *r = clampf(*r, lo, hi);
}

lf_status_t lf_step(line_follow_t *lf,
                    const line_reading_t *rd,
                    const volatile tuning_t *t,
                    float dt_s,
                    motor_cmd_t *out)
{
    const pid_gains_t g = {
        .kp = t->kp, .ki = t->ki, .kd = t->kd,
        .d_tau_s = t->d_filter_tau_s,
        .i_limit = t->i_limit, .out_limit = t->steer_limit,
    };

    if (!rd->on_line) {
        /* Gap rule: the line was centred when it vanished, so it most
         * likely continues ahead. Keep the current base speed and the
         * recent average steering (0 on a straight, the arc's turn on a
         * curve); give up after LINE_GAP_MAX_MS and pivot-search. */
        if (!lf->searching) {
            if (absf(lf->last_position) <= LINE_GAP_CENTER_MAX &&
                lf->gap_s + 0.5f * dt_s < (float)LINE_GAP_MAX_MS * 0.001f) {
                if (lf->gap_s == 0.0f) pid_reset(&lf->pid);  /* no D kick on re-entry */
                lf->gap_s += dt_s;
                float l = lf->base + lf->steer_avg;
                float r = lf->base - lf->steer_avg;
                fit_into_limits(&l, &r, t->min_speed, t->max_speed);
                out->left  = l;
                out->right = r;
                return LF_GAP;
            }
            lf->searching = 1u;
        }

        lf->lost_s += dt_s;
        /* half-tick tolerance: float rounding can't shift the timeout */
        if (lf->lost_s + 0.5f * dt_s >= (float)LINE_LOST_TIMEOUT_MS * 0.001f) {
            out->left = out->right = 0.0f;
            return LF_LOST;
        }
        /* Pivot towards the side where the line was last seen. */
        float s = t->lost_spin_speed;
        if (lf->last_position >= 0.0f) { out->left =  s; out->right = -s; }
        else                           { out->left = -s; out->right =  s; }
        lf->base = 0.0f;           /* re-ramp after finding the line */
        pid_reset(&lf->pid);
        return LF_SEARCHING;
    }

    lf->lost_s    = 0.0f;
    lf->gap_s     = 0.0f;
    lf->searching = 0u;

    /* At a crossing / T the weighted mean is meaningless -> go straight. */
    float error = rd->crossing ? 0.0f : rd->position;
    lf->last_position = error;

    /* Target base speed: slow down in curves. */
    float target = t->base_speed * (1.0f - t->curve_slowdown * absf(error));
    float floor_ = (t->curve_min_base < t->base_speed) ? t->curve_min_base : t->base_speed;
    if (target < floor_) target = floor_;

    /* Ramp up gently, slow down instantly. */
    float step = t->accel_per_s * dt_s;
    if (target > lf->base + step) lf->base += step;
    else                          lf->base  = target;

    lf->steer = pid_update(&lf->pid, &g, error, dt_s);
    {
        const float tau = (float)LINE_GAP_STEER_TAU_MS * 0.001f;
        lf->steer_avg += (lf->steer - lf->steer_avg) * (dt_s / (tau + dt_s));
    }

    /* +error = line to the right -> speed up left wheel. */
    float l = lf->base + lf->steer;
    float r = lf->base - lf->steer;
    fit_into_limits(&l, &r, t->min_speed, t->max_speed);

    out->left  = l;
    out->right = r;
    return LF_TRACKING;
}
