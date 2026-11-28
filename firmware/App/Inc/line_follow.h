/**
 * @file    line_follow.h
 * @brief   Line-following behaviour: sensor reading in, wheel commands out.
 *          Pure C, no HAL. Mirrored in sim/lf_sim.py (LineFollower class).
 */
#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>
#include "pid.h"
#include "line_logic.h"
#include "tuning.h"

typedef struct {
    float left;     /* -1..+1 duty */
    float right;
} motor_cmd_t;

typedef enum {
    LF_TRACKING = 0,    /* line seen, PID active                 */
    LF_SEARCHING,       /* line lost < timeout, pivoting to it   */
    LF_LOST,            /* line lost too long -> caller stops    */
    LF_GAP              /* line gap: driving straight, no PID    */
} lf_status_t;

typedef struct {
    pid_t    pid;
    float    last_position;
    float    base;          /* ramped base speed */
    float    steer;
    float    lost_s;        /* time spent pivot-searching            */
    float    gap_s;         /* time spent driving through a gap      */
    float    steer_avg;     /* low-passed steer, held through gaps   */
    uint8_t  searching;     /* 1 once the gap rule has given up      */
} line_follow_t;

void        lf_reset(line_follow_t *lf);
lf_status_t lf_step(line_follow_t *lf,
                    const line_reading_t *rd,
                    const volatile tuning_t *t,
                    float dt_s,
                    motor_cmd_t *out);

#endif /* LINE_FOLLOW_H */
