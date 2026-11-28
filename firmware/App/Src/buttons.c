#include "buttons.h"
#include "board.h"
#include "app_config.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       raw, stable;      /* 1 = pressed */
    uint32_t      raw_since;
    uint32_t      down_since;
    uint8_t       long_fired;
    uint8_t       ev_press, ev_short, ev_long;
} button_t;

static button_t s_btn[BTN_COUNT] = {
    [BTN_KEY1] = { .port = KEY1_GPIO_Port, .pin = KEY1_Pin },
    [BTN_KEY2] = { .port = KEY2_GPIO_Port, .pin = KEY2_Pin },
};

void buttons_init(void)
{
    /* GPIO mode/pull-up is configured by CubeMX (MX_GPIO_Init). */
    button_clear_events();
}

void buttons_update(uint32_t now_ms)
{
    for (int i = 0; i < BTN_COUNT; i++) {
        button_t *b = &s_btn[i];
        uint8_t level = (HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_RESET); /* to GND */

        if (level != b->raw) {
            b->raw = level;
            b->raw_since = now_ms;
        }

        if (b->raw != b->stable && (now_ms - b->raw_since) >= BUTTON_DEBOUNCE_MS) {
            b->stable = b->raw;
            if (b->stable) {                    /* pressed */
                b->down_since = now_ms;
                b->long_fired = 0;
                b->ev_press   = 1;
            } else if (!b->long_fired) {        /* released, short */
                b->ev_short = 1;
            }
        }

        if (b->stable && !b->long_fired &&
            (now_ms - b->down_since) >= BUTTON_LONG_PRESS_MS) {
            b->long_fired = 1;
            b->ev_long    = 1;
        }
    }
}

int button_is_down(button_id_t id) { return s_btn[id].stable; }

#define TAKE(field) do { int v = s_btn[id].field; s_btn[id].field = 0; return v; } while (0)
int button_take_press(button_id_t id) { TAKE(ev_press); }
int button_take_short(button_id_t id) { TAKE(ev_short); }
int button_take_long (button_id_t id) { TAKE(ev_long);  }

void button_clear_events(void)
{
    for (int i = 0; i < BTN_COUNT; i++) {
        s_btn[i].ev_press = s_btn[i].ev_short = s_btn[i].ev_long = 0;
    }
}
