#include "motor.h"
#include "board.h"
#include "app_config.h"
#include "tuning.h"

static uint32_t s_arr;

static void set_pair(uint32_t ch_a, uint32_t ch_b, uint32_t a, uint32_t b)
{
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM, ch_a, a);
    __HAL_TIM_SET_COMPARE(&MOTOR_TIM, ch_b, b);
}

static void drive(uint32_t ch_a, uint32_t ch_b, float cmd, int invert)
{
    if (invert) cmd = -cmd;

    float mag = (cmd < 0.0f) ? -cmd : cmd;
    if (mag < 0.001f) {                      /* zero -> coast */
        set_pair(ch_a, ch_b, 0, 0);
        return;
    }

    /* Deadband compensation: map (0,1] onto (deadband,1]. */
    float db = g_tune.motor_deadband;
    mag = db + mag * (1.0f - db);
    if (mag > 1.0f) mag = 1.0f;

    uint32_t full = s_arr + 1u;              /* CCR > ARR => 100 % high */
    uint32_t on   = (uint32_t)(mag * (float)full);

#if MOTOR_SLOW_DECAY
    /* One pin HIGH, the other PWM; drive happens while the PWM pin is LOW. */
    uint32_t off = full - on;
    if (cmd > 0.0f) set_pair(ch_a, ch_b, full, off);
    else            set_pair(ch_a, ch_b, off,  full);
#else
    /* One pin PWM, the other LOW. */
    if (cmd > 0.0f) set_pair(ch_a, ch_b, on, 0);
    else            set_pair(ch_a, ch_b, 0,  on);
#endif
}

void motor_init(void)
{
    s_arr = __HAL_TIM_GET_AUTORELOAD(&MOTOR_TIM);
    motor_coast();
    HAL_TIM_PWM_Start(&MOTOR_TIM, MOTOR_L_IN1_CH);
    HAL_TIM_PWM_Start(&MOTOR_TIM, MOTOR_L_IN2_CH);
    HAL_TIM_PWM_Start(&MOTOR_TIM, MOTOR_R_IN1_CH);
    HAL_TIM_PWM_Start(&MOTOR_TIM, MOTOR_R_IN2_CH);
    /* HAL_TIM_PWM_Start sets MOE for TIM1 (advanced timer) automatically. */
}

void motor_set(float left, float right)
{
    drive(MOTOR_L_IN1_CH, MOTOR_L_IN2_CH, left,  MOTOR_LEFT_INVERT);
    drive(MOTOR_R_IN1_CH, MOTOR_R_IN2_CH, right, MOTOR_RIGHT_INVERT);
}

void motor_brake(void)
{
    uint32_t full = s_arr + 1u;
    set_pair(MOTOR_L_IN1_CH, MOTOR_L_IN2_CH, full, full);
    set_pair(MOTOR_R_IN1_CH, MOTOR_R_IN2_CH, full, full);
}

void motor_coast(void)
{
    set_pair(MOTOR_L_IN1_CH, MOTOR_L_IN2_CH, 0, 0);
    set_pair(MOTOR_R_IN1_CH, MOTOR_R_IN2_CH, 0, 0);
}
