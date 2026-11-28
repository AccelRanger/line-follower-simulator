#ifndef LEDS_H
#define LEDS_H

#include <stdint.h>

typedef enum { LED_1 = 0, LED_2, LED_3, LED_COUNT } led_id_t;

void leds_init(void);
void led_set(led_id_t id, int on);
void led_blink(led_id_t id, uint32_t now_ms, uint32_t period_ms); /* 50 % duty */
void leds_all(int on);

#endif /* LEDS_H */
