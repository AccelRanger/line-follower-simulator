#include "robot.h"
#include "app_config.h"
#include "buttons.h"
#include "leds.h"
#include "motor.h"
#include "line_sensor.h"
#include "line_follow.h"
#include "obstacle.h"
#include "tuning.h"

static robot_state_t s_state;
static uint32_t      s_state_since;
static int           s_fault;
static line_follow_t s_lf;
static line_cal_t    s_cal_backup;

static void enter(robot_state_t st, uint32_t now)
{
    s_state       = st;
    s_state_since = now;
    leds_all(0);
    button_clear_events();      /* no stale key presses carry over */
}

static void stop_motors(void)
{
    motor_brake();
}

void robot_init(int fault_code)
{
    s_fault = fault_code;
    lf_reset(&s_lf);
    motor_coast();
    enter(fault_code ? ROBOT_FAULT : ROBOT_IDLE, 0);
}

robot_state_t robot_state(void) { return s_state; }

void robot_step(uint32_t now, float dt_s)
{
    uint16_t       raw[LINE_SENSOR_COUNT];
    line_reading_t rd;
    motor_cmd_t    cmd = { 0.0f, 0.0f };
    uint32_t       in_state = now - s_state_since;

    buttons_update(now);

    if (s_state == ROBOT_FAULT) {
        motor_coast();
        leds_all((now % 200u) < 100u);  /* all LEDs fast blink = fault */
        g_telem.state = (uint8_t)s_state;
        return;
    }

    line_sensor_read_raw(raw);
    line_process(line_sensor_cal(), raw, &rd);

    /* KEY2 = stop, works in every state. */
    if (button_take_press(BTN_KEY2)) {
        if (s_state == ROBOT_CALIBRATING) {
            *line_sensor_cal() = s_cal_backup;   /* cancel calibration */
        }
        stop_motors();
        button_clear_events();
        enter(ROBOT_IDLE, now);
    }

    switch (s_state) {

    case ROBOT_IDLE:
        motor_coast();
        led_blink(LED_1, now, 1000);              /* heartbeat */
        led_set(LED_2, rd.on_line);               /* handy for sensor check */
        if (button_take_long(BTN_KEY1)) {
            s_cal_backup = *line_sensor_cal();
            line_cal_begin(line_sensor_cal());
            enter(ROBOT_CALIBRATING, now);
        } else if (button_take_short(BTN_KEY1)) {
            enter(ROBOT_ARMED, now);
        }
        break;

    case ROBOT_CALIBRATING:
        /* Slide the robot by hand so every sensor sees line AND floor. */
        motor_coast();
        line_cal_feed(line_sensor_cal(), raw);
        led_blink(LED_3, now, 100);
        if (in_state >= CALIBRATION_TIME_MS) {
            if (!line_cal_is_valid(line_sensor_cal())) {
                *line_sensor_cal() = s_cal_backup;  /* keep the old one */
            }
            button_clear_events();
            enter(ROBOT_IDLE, now);
        }
        break;

    case ROBOT_ARMED:
        motor_coast();
        led_blink(LED_2, now, 150);
        if (in_state >= START_DELAY_MS) {
            lf_reset(&s_lf);
            button_clear_events();
            enter(ROBOT_RUNNING, now);
        }
        break;

    case ROBOT_RUNNING: {
#if FEATURE_OBSTACLE_AVOIDANCE
        obstacle_update(now);
        if (obstacle_detected()) {
            avoidance_begin(now);
            enter(ROBOT_AVOIDING, now);
            break;
        }
#endif
        lf_status_t st = lf_step(&s_lf, &rd, &g_tune, dt_s, &cmd);
        if (st == LF_LOST) {
            stop_motors();
            enter(ROBOT_LINE_LOST, now);
            break;
        }
        motor_set(cmd.left, cmd.right);
        led_set(LED_1, 1);
        led_set(LED_2, st == LF_TRACKING || st == LF_GAP);
        led_set(LED_3, st == LF_SEARCHING);
        break;
    }

    case ROBOT_AVOIDING:
        if (avoidance_step(now, &rd, &cmd)) {
            lf_reset(&s_lf);
            enter(ROBOT_RUNNING, now);
            break;
        }
        motor_set(cmd.left, cmd.right);
        led_blink(LED_1, now, 200);
        led_blink(LED_3, now, 200);
        break;

    case ROBOT_LINE_LOST:
        if (in_state > 300u) motor_coast();      /* brake briefly, then free */
        led_blink(LED_3, now, 500);
        if (button_take_short(BTN_KEY1)) {
            enter(ROBOT_ARMED, now);
        }
        break;

    default:
        stop_motors();
        enter(ROBOT_IDLE, now);
        break;
    }

    /* Telemetry for Live Expressions / STM32CubeMonitor */
    g_telem.tick_ms  = now;
    g_telem.position = rd.position;
    g_telem.on_line  = rd.on_line;
    g_telem.steer    = s_lf.steer;
    g_telem.base     = s_lf.base;
    g_telem.left     = cmd.left;
    g_telem.right    = cmd.right;
    g_telem.state    = (uint8_t)s_state;
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) g_telem.line[i] = rd.value[i];
}
