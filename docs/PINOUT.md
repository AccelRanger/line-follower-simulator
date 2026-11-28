# Pinout: ASFALT V2

Source: *ASFALT V2 - Pinout* spreadsheet. The **Used now** column shows what this firmware version touches.

## Line sensors (10× analog)

| Signal | Pin | ADC / rank | Used now | Notes |
|---|---|---|---|---|
| LNF1 | PA2 | ADC1 rank 1 | ✅ | 10 nF to GND recommended |
| LNF2 | PA3 | ADC1 rank 2 | ✅ | |
| LNF3 | PA4 | ADC1 rank 3 | ✅ | |
| LNF4 | PA5 | ADC1 rank 4 | ✅ | |
| LNF5 | PA6 | ADC1 rank 5 | ✅ | |
| LNF6 | PA7 | ADC1 rank 6 | ✅ | |
| LNF7 | PB0 | ADC1 rank 7 | ✅ | |
| LNF8 | PB1 | ADC2 rank 1 | ✅ | |
| LNF9 | PC4 | ADC2 rank 2 | ✅ | |
| LNF10 | PC5 | ADC2 rank 3 | ✅ | |

> **The rank order matters.** The firmware reads the DMA buffer by position, so `raw[0]` is ADC1 rank 1 and must be LNF1. CubeMX assigns the channel *numbers* (INPx) for you. Only the *rank* order needs to match this table.

> **About the "add cap? 10 nF" note:** yes, add it. With a 10 nF cap on the ADC pin you can use a shorter ADC sampling time, and the cap filters PWM noise coupled from the motor wires. It forms an RC filter with the sensor's output resistance. With a 10 kΩ sensor pull-up that's τ = 0.1 ms, which is fast enough for a 2 ms control loop.

## Obstacle sensors (4× analog), reserved

| Signal | Pin | ADC | Used now | Notes |
|---|---|---|---|---|
| OBS1 | PC0 | ADC2 | ❌ | Max 3.3 V at the pin |
| OBS2 | PC1 | ADC2 | ❌ | Max 3.3 V at the pin |
| OBS3 | PC2 / PC2_C | ADC2 or ADC3 | ❌ | On many H7 packages only **PC2_C** is bonded, and it goes to **ADC3** |
| OBS4 | PC3 / PC3_C | ADC2 or ADC3 | ❌ | Same as above |

## Buttons

| Signal | Pin | Mode | Function |
|---|---|---|---|
| KEY1 | PD0 | input, pull-up, switch to GND | start / restart; hold 1 s = calibrate |
| KEY2 | PD1 | input, pull-up, switch to GND | stop |

## LEDs

| Signal | Pin | Mode |
|---|---|---|
| LED1 | PE3 | GPIO output |
| LED2 | PE4 | GPIO output |
| LED3 | PE5 | GPIO output |

LEDs are assumed active-high. If yours light when the pin is LOW, set `LED_ACTIVE_HIGH 0`.

## Motors (TIM1, 2-input H-bridge per motor)

| Signal | Pin | Timer |
|---|---|---|
| Left IN1 | PE9 | TIM1_CH1 |
| Left IN2 | PE11 | TIM1_CH2 |
| Right IN1 | PE13 | TIM1_CH3 |
| Right IN2 | PE14 | TIM1_CH4 |

With IN1/IN2 PWM per motor, the driver is an IN/IN type (e.g. DRV8833, DRV8871, MX1508). `MOTOR_SLOW_DECAY 1` holds one input HIGH and PWMs the other. This gives a more linear speed-vs-duty curve and stronger braking, which suits a line follower. Set it to `0` for "PWM one pin, other LOW" (fast decay).

## I2C and ToF, reserved

| Bus | SCL | SDA | Device | Used now |
|---|---|---|---|---|
| I2C1 (AF4) | PB8 | PB9 | 2× ToF | ❌ |
| I2C4 (AF4) | PD12 | PD13 | OLED | ❌ |

| Signal | Pin | Function |
|---|---|---|
| XSHUT1 | PE0 | ToF 1 shutdown (give each ToF its own I2C address at boot) |
| XSHUT2 | PE1 | ToF 2 shutdown |

Configure PE0/PE1 as outputs, **initial level LOW**, so both ToF chips stay off until the obstacle code wakes them.

## Debug

| Signal | Pin |
|---|---|
| SWDIO | PA13 |
| SWCLK | PA14 |
