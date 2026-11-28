/**
 * @file    line_logic.h
 * @brief   Pure maths for the 10-sensor bar (no HAL here - unit-testable and
 *          mirrored 1:1 in sim/lf_sim.py).
 */
#ifndef LINE_LOGIC_H
#define LINE_LOGIC_H

#include <stdint.h>
#include "app_config.h"

typedef struct {
    uint16_t min[LINE_SENSOR_COUNT];
    uint16_t max[LINE_SENSOR_COUNT];
} line_cal_t;

typedef struct {
    uint16_t value[LINE_SENSOR_COUNT]; /* 0..1000, 1000 = fully on line   */
    float    position;                 /* -1..+1, valid only if on_line   */
    uint8_t  on_line;
    uint8_t  crossing;                 /* many sensors active (T / cross) */
    uint8_t  active_count;
} line_reading_t;

void line_cal_defaults(line_cal_t *cal);
void line_cal_begin(line_cal_t *cal);                 /* min=max_adc, max=0 */
void line_cal_feed(line_cal_t *cal, const uint16_t raw[LINE_SENSOR_COUNT]);
int  line_cal_is_valid(const line_cal_t *cal);

/** raw ADC -> normalised values + position. */
void line_process(const line_cal_t *cal,
                  const uint16_t raw[LINE_SENSOR_COUNT],
                  line_reading_t *out);

#endif /* LINE_LOGIC_H */
