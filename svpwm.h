/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    svpwm.h
  * @brief   SVPWM library for STM32F411 — STGIB15CH60TS-L
  *
  * Third-harmonic injection Space-Vector PWM.
  * Algorithm is identical (bit-for-bit equivalent) to the STM32F103
  * MainW3p.c reference implementation:
  *   - V/f voltage law:  K_ratio = f/950  (boost at low speed)
  *   - Waveform:         CCR = ARR/2 + amp*(sin(theta) + 0.18*sin(3*theta))
  *   - Phase sequence:   A=0 deg, B=+240 deg, C=+120 deg  (forward)
  *                       A=0 deg, B=+120 deg, C=+240 deg  (reverse)
  *   - Table size:       50000 / hz10  steps per electrical period
  *
  * Update mechanism: ISR-based (TIM1 Update @ 5 kHz) — replaces F103 DMA.
  *
  ******************************************************************************
  * @attention
  *   Add ONE line to stm32f4xx_it.c inside TIM1_UP_TIM10_IRQHandler,
  *   AFTER the HAL_TIM_IRQHandler() call:
  *
  *     void TIM1_UP_TIM10_IRQHandler(void)
  *     {
  *       HAL_TIM_IRQHandler(&htim1);
  *       SVPWM_UpdateISR();          // <-- add this line
  *     }
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef SVPWM_H
#define SVPWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"        /* PWM_PERIOD_CYCLES, REP_COUNTER — single source of truth */
#include <stdbool.h>
#include <stdint.h>

/* =========================================================================
 * Hardware constants — DERIVED from tim.h macros (single source of truth).
 * Changing PWM_PERIOD_CYCLES or REP_COUNTER in tim.h automatically
 * updates all SVPWM timing without touching this file.
 *
 * TIM1: center-aligned, Prescaler=0, ARR=PWM_PERIOD_CYCLES/2=5000 → 10 kHz
 *       RepCounter=REP_COUNTER=1 → Update ISR fires every 2 overflows → 5 kHz
 *
 * Derivation:
 *   fTIM        = SVPWM_FTIM_HZ = 100 MHz  (APB2=100 MHz, Prescaler=0)
 *   ARR         = PWM_PERIOD_CYCLES / 2     (center-aligned: period=2×ARR counts)
 *   carrier Hz  = fTIM / PWM_PERIOD_CYCLES  = 10 kHz
 *   update Hz   = carrier / (REP_COUNTER+1) = 5 kHz
 * ========================================================================= */

/** TIM1 counter clock frequency (Hz). APB2=100 MHz, TIM1 Prescaler=0.     */
#define SVPWM_FTIM_HZ    100000000UL

/** TIM1 ARR — counter reloads at this value (center-aligned, 10 kHz PWM). */
#define SVPWM_ARR        ((uint16_t)((PWM_PERIOD_CYCLES) / 2U))

/** Mid-point CCR value = 50 % duty cycle (zero net voltage).              */
#define SVPWM_ARR_HALF   ((uint16_t)((PWM_PERIOD_CYCLES) / 4U))

/** ISR call rate (Hz): fTIM / PWM_PERIOD_CYCLES / (REP_COUNTER + 1).     */
#define SVPWM_UPDATE_HZ  ((uint16_t)(SVPWM_FTIM_HZ \
                           / (uint32_t)(PWM_PERIOD_CYCLES) \
                           / (uint32_t)((REP_COUNTER) + 1U)))

/* Maximum waveform table length — limits minimum output frequency to 5 Hz  */
#define SVPWM_MAX_STEPS      1000U

/* Frequency limits (value = Hz × 10, e.g. 500 = 50.0 Hz)                  */
#define SVPWM_MIN_HZ10       50U       /**< 5.0 Hz  — matches SVPWM_MAX_STEPS      */
#define SVPWM_MAX_HZ10       1000U     /**< 100.0 Hz                               */

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief  Initialise SVPWM state. Call once before SVPWM_SetFrequency().
 *         Does NOT start PWM outputs — call SVPWM_Start() to enable them.
 */
void     SVPWM_Init        (void);

/**
 * @brief  Set output frequency and rebuild the waveform table.
 *         Safe to call while running — update is applied glitch-free at the
 *         next electrical period boundary (identical to F103 NeedUpdateHz).
 * @param  hz10  Desired frequency × 10  (e.g. 500 for 50.0 Hz).
 *               Clamped to [SVPWM_MIN_HZ10, SVPWM_MAX_HZ10].
 */
void     SVPWM_SetFrequency(uint16_t hz10);

/**
 * @brief  Set rotation direction.
 *         If motor is running, direction takes effect at the next period
 *         boundary (causes a seamless phase-sequence reversal).
 * @param  reverse  false = forward (B+240 deg, C+120 deg)
 *                  true  = reverse (B+120 deg, C+240 deg)
 */
void     SVPWM_SetDirection(bool reverse);

/**
 * @brief  Enable TIM1 complementary PWM outputs and begin modulation.
 *         SVPWM_SetFrequency() must be called first.
 *         Explicitly enables TIM1 Update interrupt (UIE) so that
 *         TIM1_UP_TIM10_IRQHandler fires at 5 kHz and SVPWM_UpdateISR runs.
 */
void     SVPWM_Start       (void);

/**
 * @brief  Disable all TIM1 PWM outputs and halt modulation.
 *         CCR registers are set to ARR/2 (zero voltage) before stopping.
 */
void     SVPWM_Stop        (void);

/**
 * @brief  ISR step function — MUST be called from TIM1_UP_TIM10_IRQHandler.
 *         Writes CCR1/CCR2/CCR3 and advances the waveform index.
 *         Execution time: < 1 us on STM32F411 @ 100 MHz.
 */
void     SVPWM_UpdateISR   (void);

/** @brief  Returns true while PWM outputs are active.                      */
bool     SVPWM_IsRunning   (void);

/** @brief  Returns the current frequency setting (Hz x 10).               */
uint16_t SVPWM_GetHz10     (void);

#ifdef __cplusplus
}
#endif

#endif /* SVPWM_H */
