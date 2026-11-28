#include "leds.h"
#include "board.h"
#include "app_config.h"

static GPIO_TypeDef *const s_port[LED_COUNT] = { LED1_GPIO_Port, LED2_GPIO_Port, LED3_GPIO_Port };
static const uint16_t      s_pin [LED_COUNT] = { LED1_Pin,       LED2_Pin,       LED3_Pin       };

void leds_init(void) { leds_all(0); }

void led_set(led_id_t id, int on)
{
    GPIO_PinState st = ((on != 0) == (LED_ACTIVE_HIGH != 0)) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(s_port[id], s_pin[id], st);
}

void led_blink(led_id_t id, uint32_t now_ms, uint32_t period_ms)
{
    led_set(id, (now_ms % period_ms) < (period_ms / 2u));
}

void leds_all(int on)
{
    for (int i = 0; i < LED_COUNT; i++) led_set((led_id_t)i, on);
}
