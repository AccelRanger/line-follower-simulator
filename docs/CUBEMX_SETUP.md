# CubeMX / STM32CubeIDE setup

Your pinout uses PC2_C/PC3_C, ADC3 and I2C4, so the board is an **STM32H7** (H743/H753/H723/H733 family). The settings below assume that. Names may differ slightly between CubeMX versions.

---

## 1. System

| Where | Setting |
|---|---|
| **SYS** | Debug: *Serial Wire* (PA13/PA14). Timebase: *SysTick* |
| **RCC** | HSE as fitted on your board. Clock tree: any valid config; the code reads timer and core clocks at runtime |
| **CORTEX_M7** | ICache: **Enabled**. DCache: Enabled or Disabled; the code handles both (step 4) |

## 2. GPIO (set the **User Label**; the code uses these names)

| Pin | Mode | Pull | Initial level | User Label |
|---|---|---|---|---|
| PE3 | Output push-pull | none | Low | `LED1` |
| PE4 | Output push-pull | none | Low | `LED2` |
| PE5 | Output push-pull | none | Low | `LED3` |
| PD0 | Input | **Pull-up** | – | `KEY1` |
| PD1 | Input | **Pull-up** | – | `KEY2` |
| PE0 | Output push-pull | none | **Low** | `XSHUT1` (ToF off for now) |
| PE1 | Output push-pull | none | **Low** | `XSHUT2` |

## 3. Motors: TIM1

| Setting | Value |
|---|---|
| Clock source | Internal |
| Channel 1..4 | **PWM Generation CHx** (*not* CHxN) on PE9, PE11, PE13, PE14 |
| Prescaler | `0` |
| Counter period (ARR) | `timer_clock / 20 000 − 1` → 20 kHz, above hearing range. E.g. 240 MHz → `11999`, 200 MHz → `9999` |
| Auto-reload preload | Enable |
| PWM mode | PWM mode 1, Pulse 0, polarity High, Output compare preload Enable |
| Break / dead-time | Disabled / 0 |

You don't need to hard-code the ARR anywhere: `motor.c` reads it at startup.

## 4. Line sensors: ADC1 + ADC2 + DMA (+ TIM6 trigger)

### TIM6 (scan trigger)

| Setting | Value |
|---|---|
| Activated | ✅ |
| Prescaler | `timer_clock/1 MHz − 1` (e.g. 240 MHz → `239`) |
| Counter period | `199` → 5 kHz, a fresh sensor scan every 200 µs |
| Trigger Event Selection (TRGO) | **Update Event** |

Why a timer trigger instead of continuous mode: continuous mode re-converts as fast as possible, and every scan fires DMA interrupts, tens of thousands per second for no benefit. If you'd rather skip TIM6, set `ADC_USE_TIM6_TRIGGER 0` in `app_config.h` and enable *Continuous Conversion Mode* with a long sampling time (387.5 cycles).

### ADC1: LNF1..LNF7

Enable channels on PA2, PA3, PA4, PA5, PA6, PA7, PB0 (CubeMX names them INPx, all *single-ended*).

| Setting | Value |
|---|---|
| Mode | Independent |
| Resolution | **16 bit** |
| Scan conversion | Enabled |
| Continuous conversion | **Disabled** (TIM6 trigger) |
| Number of conversions | `7` |
| External trigger source | **Timer 6 Trigger Out event**, rising edge |
| Conversion data management | **DMA Circular Mode** |
| Overrun | Overrun data overwritten |
| Rank 1..7 | **PA2, PA3, PA4, PA5, PA6, PA7, PB0**, in this order |
| Sampling time | 64.5 cycles (with 10 nF caps); 387.5 cycles without |

### ADC2: LNF8..LNF10

Channels on PB1, PC4, PC5. Same settings as ADC1, but with **3 conversions**, ranks **PB1, PC4, PC5**.

(Later, the OBS sensors go here as ranks 4+, or onto ADC3; see EXTENDING.md.)

### DMA

| Request | Stream | Direction | Mode | Data width (P/M) | Memory increment |
|---|---|---|---|---|---|
| ADC1 | DMA1 Stream 0 | Periph → Mem | **Circular** | Half Word / Half Word | ✅ |
| ADC2 | DMA1 Stream 1 | Periph → Mem | **Circular** | Half Word / Half Word | ✅ |

### ADC clock

In *Clock Configuration*, the ADC kernel clock (PLL2P / PLL3R / per_ck) must stay in the range CubeMX accepts with no red fields. ~25–50 MHz is typical.

### ⚠️ H7 pitfall: where the DMA buffer lives

On the H7, **DMA1/DMA2 cannot access DTCM RAM (0x2000_0000)**. Some linker scripts place `.bss` there. `line_sensor_init()` checks the buffer address. If it's in DTCM, the robot goes to **FAULT** (all three LEDs blinking) instead of silently reading zeros.

To fix it:

1. Open `STM32H7xxxx_FLASH.ld`. If `.bss` ends with `>DTCMRAM`, add this before `.bss`:
   ```ld
   .dma_buffer (NOLOAD) :
   {
     . = ALIGN(32);
     *(.dma_buffer)
     . = ALIGN(32);
   } >RAM_D1
   ```
2. In `app_config.h`, set `ADC_BUF_IN_DMA_SECTION 1`.

RAM_D1 is AXI SRAM at 0x2400_0000. It's always clocked and every DMA can reach it.

**DCache:** if enabled, `line_sensor.c` invalidates the 32-byte-aligned buffers before every read, so you don't need an MPU region.

## 5. Not used yet (configure now or later)

| Peripheral | Pins | Notes |
|---|---|---|
| I2C1 | PB8 / PB9 (AF4) | Fast mode 400 kHz. For the 2× ToF |
| I2C4 | PD12 / PD13 (AF4) | For the OLED |
| ADC2/ADC3 | PC0..PC3 | OBS1..OBS4 |

## 6. Add the code to the project

**Simplest way:** copy `firmware/App/Inc/*.h` into `Core/Inc/` and `firmware/App/Src/*.c` into `Core/Src/`. CubeIDE then compiles them with no path changes.

(Alternative: keep an `App/` folder and add `App/Inc` to *Properties → C/C++ Build → Settings → Include paths* and `App/Src` as a source folder.)

Then edit `main.c`, **only inside USER CODE blocks**, so CubeMX regeneration keeps your changes:

```c
/* USER CODE BEGIN Includes */
#include "app.h"
/* USER CODE END Includes */

...
  /* USER CODE BEGIN 2 */
  app_init();
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    app_loop();
  }
  /* USER CODE END 3 */
```

`app_loop()` returns immediately when it isn't yet time for the next 2 ms step, so it's safe to add other non-blocking code to the loop later.

## 7. Recommended for tuning

Enable the FPU (`-mfpu=fpv5-d16 -mfloat-abi=hard`, the CubeIDE default for H7). All control maths is single-precision `float`.
