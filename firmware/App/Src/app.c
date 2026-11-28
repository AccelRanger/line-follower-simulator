#include "app.h"
#include "main.h"
#include "app_config.h"
#include "tuning.h"
#include "leds.h"
#include "buttons.h"
#include "motor.h"
#include "line_sensor.h"
#include "obstacle.h"
#include "robot.h"

static uint32_t s_next_tick;

static void cycle_counter_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(CORE_CM7)
    DWT->LAR = 0xC5ACCE55;      /* unlock on some Cortex-M7 parts */
#endif
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void app_init(void)
{
    tuning_load_defaults();
    leds_init();
    buttons_init();
    motor_init();
    cycle_counter_init();

    ls_status_t ls = line_sensor_init();
    obstacle_init();
    robot_init((int)ls);        /* non-zero => FAULT state, all LEDs blink */

    s_next_tick = HAL_GetTick();
}

void app_loop(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - s_next_tick) < 0) {
        return;                 /* not yet time for the next control step */
    }

    s_next_tick += CONTROL_PERIOD_MS;
    if ((int32_t)(now - s_next_tick) > 10 * CONTROL_PERIOD_MS) {
        s_next_tick = now;      /* fell far behind (debugger halt) -> resync */
    }

    uint32_t c0 = DWT->CYCCNT;
    robot_step(now, (float)CONTROL_PERIOD_MS * 0.001f);
    g_telem.loop_us = (DWT->CYCCNT - c0) / (SystemCoreClock / 1000000u);
}
