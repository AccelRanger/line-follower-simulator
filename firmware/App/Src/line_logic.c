#include "line_logic.h"

/* Sensor i sits at x_i = i - (N-1)/2  ->  -4.5 ... +4.5 for N = 10.
 * Position = weighted mean of x_i, divided by 4.5 so the result is -1..+1. */
#define HALF_SPAN   ((LINE_SENSOR_COUNT - 1) * 0.5f)

void line_cal_defaults(line_cal_t *cal)
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        cal->min[i] = LINE_DEFAULT_MIN;
        cal->max[i] = LINE_DEFAULT_MAX;
    }
}

void line_cal_begin(line_cal_t *cal)
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        cal->min[i] = 0xFFFF;
        cal->max[i] = 0;
    }
}

void line_cal_feed(line_cal_t *cal, const uint16_t raw[LINE_SENSOR_COUNT])
{
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (raw[i] < cal->min[i]) cal->min[i] = raw[i];
        if (raw[i] > cal->max[i]) cal->max[i] = raw[i];
    }
}

int line_cal_is_valid(const line_cal_t *cal)
{
    /* Each sensor must have seen a real contrast difference (~5 % of 16 bit). */
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (cal->max[i] <= cal->min[i] ||
            (uint32_t)(cal->max[i] - cal->min[i]) < 3000u) {
            return 0;
        }
    }
    return 1;
}

void line_process(const line_cal_t *cal,
                  const uint16_t raw[LINE_SENSOR_COUNT],
                  line_reading_t *out)
{
    float    weighted = 0.0f;
    uint32_t sum      = 0;
    uint8_t  active   = 0;

    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        /* physical index -> logical index (left to right) */
        int src = LINE_SENSOR_REVERSED ? (LINE_SENSOR_COUNT - 1 - i) : i;

        int32_t span = (int32_t)cal->max[src] - (int32_t)cal->min[src];
        int32_t v    = 0;
        if (span > 0) {
            v = ((int32_t)raw[src] - (int32_t)cal->min[src]) * 1000 / span;
        }
        if (v < 0)    v = 0;
        if (v > 1000) v = 1000;
#if !LINE_GIVES_HIGH_ADC
        v = 1000 - v;
#endif
        if (v < LINE_NOISE_FLOOR) v = 0;

        out->value[i] = (uint16_t)v;
        sum      += (uint32_t)v;
        weighted += (float)v * ((float)i - HALF_SPAN);
        if (v >= LINE_ACTIVE_LEVEL) active++;
    }

    out->active_count = active;
    out->on_line      = (sum >= LINE_DETECT_SUM) ? 1 : 0;
    out->crossing     = (active >= LINE_CROSSING_COUNT) ? 1 : 0;
    out->position     = out->on_line ? (weighted / (float)sum) / HALF_SPAN : 0.0f;
}
