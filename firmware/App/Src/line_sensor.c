#include "line_sensor.h"
#include "board.h"
#include <string.h>

/*
 * STM32H7 DMA notes (read docs/CUBEMX_SETUP.md step 4):
 *  - DMA1/DMA2 can NOT access DTCM RAM (0x2000_0000). The buffers must sit in
 *    AXI SRAM (0x2400_0000). If your linker script puts .bss in DTCM, set
 *    ADC_BUF_IN_DMA_SECTION to 1 and add a .dma_buffer section in RAM_D1 to
 *    the linker script. line_sensor_init() refuses to start otherwise
 *    (robot goes to FAULT, all three LEDs blink).
 *  - With D-cache on, the buffer is invalidated before every read. Buffers are
 *    32-byte aligned and 32 bytes long so invalidation never touches other
 *    variables.
 */
#if ADC_BUF_IN_DMA_SECTION
#define LINE_ADC_BUF_SECTION __attribute__((section(".dma_buffer")))
#else
#define LINE_ADC_BUF_SECTION
#endif

#if ADC_USE_TIM6_TRIGGER
extern TIM_HandleTypeDef htim6;
#endif

#define BUF_WORDS 16   /* 16 x uint16 = 32 bytes = one cache line */

static volatile uint16_t adc1_buf[BUF_WORDS] __attribute__((aligned(32))) LINE_ADC_BUF_SECTION;
static volatile uint16_t adc2_buf[BUF_WORDS] __attribute__((aligned(32))) LINE_ADC_BUF_SECTION;

line_cal_t g_line_cal;   /* global so you can watch it in Live Expressions */

static int in_dtcm(const volatile void *p)
{
    uint32_t a = (uint32_t)(uintptr_t)p;
    return (a >= 0x20000000u) && (a < 0x20020000u);
}

static void invalidate(const volatile void *p, int32_t bytes)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (SCB->CCR & SCB_CCR_DC_Msk) {
        SCB_InvalidateDCache_by_Addr((void *)(uintptr_t)p, bytes);
    }
#else
    (void)p; (void)bytes;
#endif
}

ls_status_t line_sensor_init(void)
{
    line_cal_defaults(&g_line_cal);
    memset((void *)adc1_buf, 0, sizeof adc1_buf);
    memset((void *)adc2_buf, 0, sizeof adc2_buf);

    if (in_dtcm(adc1_buf) || in_dtcm(adc2_buf)) {
        return LS_ERR_BUFFER_IN_DTCM;
    }

    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK) {
        return LS_ERR_ADC_CAL;
    }

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_buf, ADC1_CHANNELS) != HAL_OK ||
        HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_buf, ADC2_CHANNELS) != HAL_OK) {
        return LS_ERR_ADC_START;
    }
#if ADC_USE_TIM6_TRIGGER
    if (HAL_TIM_Base_Start(&htim6) != HAL_OK) {
        return LS_ERR_ADC_START;
    }
#endif
    return LS_OK;
}

void line_sensor_read_raw(uint16_t raw[LINE_SENSOR_COUNT])
{
    invalidate(adc1_buf, sizeof adc1_buf);
    invalidate(adc2_buf, sizeof adc2_buf);

    /* ADC1 rank 1..7 = LNF1..LNF7, ADC2 rank 1..3 = LNF8..LNF10 */
    for (int i = 0; i < ADC1_CHANNELS; i++) raw[i] = adc1_buf[i];
    for (int i = 0; i < 3; i++)             raw[ADC1_CHANNELS + i] = adc2_buf[i];
}

line_cal_t *line_sensor_cal(void)
{
    return &g_line_cal;
}
