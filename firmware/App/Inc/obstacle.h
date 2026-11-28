/**
 * @file    obstacle.h
 * @brief   Placeholder for obstacle detection + avoidance (2x ToF on I2C1,
 *          OBS1..OBS4 analog). Compiled in, but does nothing until
 *          FEATURE_OBSTACLE_AVOIDANCE = 1. See docs/EXTENDING.md.
 */
#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdint.h>
#include "line_follow.h"

void obstacle_init(void);
void obstacle_update(uint32_t now_ms);  /* poll sensors (non-blocking!)      */
int  obstacle_detected(void);           /* 1 = start avoiding                */

void avoidance_begin(uint32_t now_ms);
/** Fills wheel commands. Returns 1 when the manoeuvre is done and the robot
 *  should go back to line following. */
int  avoidance_step(uint32_t now_ms, const line_reading_t *rd, motor_cmd_t *out);

#endif /* OBSTACLE_H */
