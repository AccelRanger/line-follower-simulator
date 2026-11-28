#include "obstacle.h"
#include "app_config.h"

/*
 * TODO (when the ToF sensors go in):
 *  obstacle_init():   pull XSHUT1 (PE0) + XSHUT2 (PE1) low, release one at a
 *                     time and give each VL53L0X/VL53L1X its own I2C address,
 *                     start continuous ranging.
 *  obstacle_update(): read distances without blocking (interrupt or DMA I2C,
 *                     or poll "data ready" every 20-50 ms).
 *  obstacle_detected(): front distance < threshold for N consecutive samples.
 *  avoidance_step():  timed or distance-based manoeuvre, e.g.
 *                     turn 90 deg -> drive past -> turn back -> drive until
 *                     rd->on_line -> return 1.
 */

void obstacle_init(void)                 { }
void obstacle_update(uint32_t now_ms)    { (void)now_ms; }
int  obstacle_detected(void)             { return 0; }
void avoidance_begin(uint32_t now_ms)    { (void)now_ms; }

int avoidance_step(uint32_t now_ms, const line_reading_t *rd, motor_cmd_t *out)
{
    (void)now_ms; (void)rd;
    out->left = out->right = 0.0f;
    return 1;   /* nothing to do -> immediately back to line following */
}
