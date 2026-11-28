/**
 * @file    line_sensor.h
 * @brief   ADC1 + ADC2 circular DMA for LNF1..LNF10.
 */
#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdint.h>
#include "line_logic.h"

typedef enum {
    LS_OK = 0,
    LS_ERR_BUFFER_IN_DTCM,  /* DMA cannot reach DTCM RAM on the H7        */
    LS_ERR_ADC_CAL,
    LS_ERR_ADC_START,
} ls_status_t;

ls_status_t  line_sensor_init(void);
void         line_sensor_read_raw(uint16_t raw[LINE_SENSOR_COUNT]);
line_cal_t  *line_sensor_cal(void);     /* active calibration */

#endif /* LINE_SENSOR_H */
