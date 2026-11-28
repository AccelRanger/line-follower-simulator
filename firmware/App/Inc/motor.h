/**
 * @file    motor.h
 * @brief   Two DC motors on a 2-input H-bridge (IN1/IN2 PWM per motor,
 *          e.g. DRV8833 / DRV8871 / MX1508) driven by TIM1 CH1..CH4.
 */
#ifndef MOTOR_H
#define MOTOR_H

void motor_init(void);
void motor_set(float left, float right);   /* -1..+1, deadband compensated */
void motor_brake(void);                    /* both pins HIGH               */
void motor_coast(void);                    /* both pins LOW                */

#endif /* MOTOR_H */
