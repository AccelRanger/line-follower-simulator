/**
 * @file    board.h
 * @brief   ASFALT V2 pin map. If you set the User Labels in CubeMX
 *          (LED1, LED2, LED3, KEY1, KEY2) main.h already defines these and
 *          the fallbacks below are ignored.
 */
#ifndef BOARD_H
#define BOARD_H

#include "main.h"

#ifndef LED1_Pin
#define LED1_Pin        GPIO_PIN_3
#define LED1_GPIO_Port  GPIOE
#endif
#ifndef LED2_Pin
#define LED2_Pin        GPIO_PIN_4
#define LED2_GPIO_Port  GPIOE
#endif
#ifndef LED3_Pin
#define LED3_Pin        GPIO_PIN_5
#define LED3_GPIO_Port  GPIOE
#endif
#ifndef KEY1_Pin
#define KEY1_Pin        GPIO_PIN_0
#define KEY1_GPIO_Port  GPIOD
#endif
#ifndef KEY2_Pin
#define KEY2_Pin        GPIO_PIN_1
#define KEY2_GPIO_Port  GPIOD
#endif

/* Motor PWM channels on TIM1 */
#define MOTOR_TIM               htim1
#define MOTOR_L_IN1_CH          TIM_CHANNEL_1   /* PE9  */
#define MOTOR_L_IN2_CH          TIM_CHANNEL_2   /* PE11 */
#define MOTOR_R_IN1_CH          TIM_CHANNEL_3   /* PE13 */
#define MOTOR_R_IN2_CH          TIM_CHANNEL_4   /* PE14 */

extern TIM_HandleTypeDef htim1;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;

#endif /* BOARD_H */
