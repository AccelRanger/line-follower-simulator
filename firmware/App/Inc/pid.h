/**
 * @file    pid.h
 * @brief   Hardware-independent PID controller.
 *
 * - Derivative is low-pass filtered (first order, time constant tau).
 * - Integral is clamped and stops integrating while the output saturates
 *   in the same direction (anti-windup).
 * - Gains are passed on every update, so live-tuned values take effect
 *   immediately.
 */
#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;
    float d_tau_s;      /* derivative filter time constant  */
    float i_limit;      /* |integral contribution| limit    */
    float out_limit;    /* |output| limit                   */
} pid_gains_t;

typedef struct {
    float integral;     /* already multiplied by ki          */
    float prev_error;
    float d_filtered;
    float p_term, i_term, d_term;   /* last terms, for telemetry */
    int   primed;       /* 0 until the first sample          */
} pid_t;

void  pid_reset(pid_t *pid);
float pid_update(pid_t *pid, const pid_gains_t *g, float error, float dt_s);

#endif /* PID_H */
