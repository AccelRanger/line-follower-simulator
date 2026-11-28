/**
 * @file    robot.h
 * @brief   Top-level state machine.
 *
 *   IDLE --key1 short--> ARMED --START_DELAY--> RUNNING
 *   IDLE --key1 long---> CALIBRATING --CALIBRATION_TIME--> IDLE
 *   RUNNING --line lost too long--> LINE_LOST --key1--> ARMED
 *   RUNNING --obstacle (future)--> AVOIDING --done--> RUNNING
 *   any state --key2--> IDLE (motors stop)
 */
#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

typedef enum {
    ROBOT_IDLE = 0,
    ROBOT_CALIBRATING,
    ROBOT_ARMED,
    ROBOT_RUNNING,
    ROBOT_LINE_LOST,
    ROBOT_AVOIDING,
    ROBOT_FAULT,
} robot_state_t;

void          robot_init(int fault_code);
void          robot_step(uint32_t now_ms, float dt_s);
robot_state_t robot_state(void);

#endif /* ROBOT_H */
