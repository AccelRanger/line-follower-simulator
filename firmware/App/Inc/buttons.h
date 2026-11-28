/**
 * @file    buttons.h
 * @brief   Debounced KEY1 / KEY2 (active low, internal pull-up).
 *          Events are latched until read with button_take_*().
 */
#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdint.h>

typedef enum { BTN_KEY1 = 0, BTN_KEY2, BTN_COUNT } button_id_t;

void buttons_init(void);
void buttons_update(uint32_t now_ms);

int  button_is_down(button_id_t id);
int  button_take_press(button_id_t id);   /* edge: just went down              */
int  button_take_short(button_id_t id);   /* released before long-press time   */
int  button_take_long(button_id_t id);    /* held for BUTTON_LONG_PRESS_MS     */
void button_clear_events(void);

#endif /* BUTTONS_H */
