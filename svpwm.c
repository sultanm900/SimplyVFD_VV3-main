/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    svpwm.c
  * @brief   SVPWM library — STM32F411 port of STM32F103 MainW3p.c
  *
  * Algorithm equivalence map (F103 → F411):
  * ┌─────────────────────────────┬──────────────────────────────────────────┐
  * │ F103  (MainW3p.c)           │ F411  (this file)                        │
  * ├─────────────────────────────┼──────────────────────────────────────────┤
  * │ sin_table_update()          │ _rebuild_table()                         │
  * │ sinM[]   (uint8_t)          │ sinM_work[] → sinM_live[] (uint16_t CCR) │
  * │ sinA/B/C[] + DMA circular   │ sinM_live[] with index offset in ISR     │
  * │ DMA1_Ch2_IRQHandler         │ SVPWM_UpdateISR() in TIM1_UP_IRQHandler  │
  * │ NeedUpdateHz flag           │ svpwm_need_apply flag                    │
  * │ TIM_PERIOD = 125            │ SVPWM_ARR      = 5000                    │
  * │ — (no equivalent)           │ SVPWM_ARR_HALF = 2500  (center offset)   │
  * │ OCPolarity_Low (inverted)   │ OCPolarity_HIGH + center offset          │
  * │ prescaler change for freq   │ table-size change for freq               │
  * └─────────────────────────────┴──────────────────────────────────────────┘
  *
  * V/f law (identical to F103 sin_table_update):
  *   if   hz10 <  40  →  K = 0.08
  *   elif hz10 < 110  →  K = 0.15
  *   else             →  K = hz10 / 950     (max 0.5)
  *   amp = K × 1.15 × ARR/2
  *
  * Waveform (per step i, table size = steps):
  *   theta = PI × 2.02 × i / steps
  *   CCR   = ARR/2 + amp × ( sin(theta) + 0.18 × sin(3*theta) )
  *
  * Phase offsets (F103 DMA1_Channel2_IRQHandler logic):
  *   Forward : A=0, B=+2/3 period, C=+1/3 period
  *   Reverse : A=0, B=+1/3 period, C=+2/3 period
  *
  * Update interrupt note:
  *   HAL_TIM_PWM_Start() / HAL_TIMEx_PWMN_Start() do NOT enable the TIM1
  *   Update interrupt (UIE bit in DIER).  SVPWM_Start() calls
  *   __HAL_TIM_ENABLE_IT(TIM_IT_UPDATE) explicitly so that
  *   TIM1_UP_TIM10_IRQHandler fires at 5 kHz and SVPWM_UpdateISR() runs.
  *   Without this, svpwm_need_apply is never cleared and SVPWM_SetFrequency()
  *   spin-waits forever during the ramp, causing an IWDG reset in ~1 s.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "svpwm.h"
#include "tim.h"
#include <math.h>
#include <string.h>

/* Private defines -----------------------------------------------------------*/
#define SVPWM_PI     3.14159f
#define SVPWM_1_15   1.15f          /* SVPWM gain ≈ 2/√3, matches F103 ×1.15 */

/* Private variables ---------------------------------------------------------*/

/*
 * Double-buffer for the waveform CCR table.
 *   sinM_live — the buffer the ISR reads from.
 *   sinM_work — the buffer _rebuild_table() writes to (never accessed by ISR
 *               while svpwm_need_apply == false).
 * After rebuild, a pointer swap occurs atomically inside the ISR at the
 * next period boundary — identical to how F103 stops DMA, swaps sinA/B/C,
 * then restarts DMA in DMA1_Channel2_IRQHandler.
 */
static uint16_t  sinM_A[SVPWM_MAX_STEPS];       /* physical buffer A */
static uint16_t  sinM_B[SVPWM_MAX_STEPS];       /* physical buffer B */
static uint16_t *sinM_live = sinM_A;             /* ISR reads here    */
static uint16_t *sinM_work = sinM_B;             /* main writes here  */

/* Live waveform parameters — written by ISR on buffer swap, read by ISR */
static volatile uint16_t svpwm_steps   = 0;     /* steps per electrical period */
static volatile uint16_t svpwm_oA      = 0;     /* index offset for phase B    */
static volatile uint16_t svpwm_oB      = 0;     /* index offset for phase C    */
static volatile uint16_t svpwm_idx     = 0;     /* current step counter        */
static volatile bool     svpwm_running = false;

/* Pending parameters — written by main, consumed by ISR (like NeedUpdateHz) */
static volatile uint16_t svpwm_next_steps = 0;
static volatile uint16_t svpwm_next_oA   = 0;
static volatile uint16_t svpwm_next_oB   = 0;
static volatile bool     svpwm_need_apply = false;

/* User-facing state */
static uint16_t svpwm_hz10    = 0;
static bool     svpwm_reverse = false;

/* Private function prototypes -----------------------------------------------*/
static void _rebuild_table(uint16_t hz10, bool reverse);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief  Rebuild the CCR waveform table into sinM_work[].
 *         Runs in main context only (never called from ISR).
 *         Mirrors F103: sin_table_update() + phase-offset logic from
 *         DMA1_Channel2_IRQHandler.
 *
 * @param  hz10     Output frequency × 10 (Hz×10).
 * @param  reverse  false = forward phase sequence, true = reverse.
 */
static void _rebuild_table(uint16_t hz10, bool reverse)
{
    /* -----------------------------------------------------------------------
     * V/f voltage law — identical to F103 sin_table_update()
     * --------------------------------------------------------------------- */
    float K;
    if      (hz10 < 40U)  K = 0.08f;
    else if (hz10 < 110U) K = 0.15f;
    else                  K = (float)hz10 / 950.0f;
    if (K > 0.5f)         K = 0.5f;

    /* amplitude in CCR counts
     * F103: K_final = TIM_PERIOD * K * 1.15  → sinM = K_final * (sin + ...)
     * F411: center at ARR_HALF; amp = K * 1.15 * ARR_HALF                  */
    float amp = K * SVPWM_1_15 * (float)SVPWM_ARR_HALF;

    /* -----------------------------------------------------------------------
     * Table size (steps per electrical period)
     * Mirrors F103 SetPrescaler:
     *   F103: steps = ((53000 / CurHz) / 3) * 3
     *   F411: steps = ((50000 / hz10)  / 3) * 3
     *         (50000 = SVPWM_UPDATE_HZ × 10, exact equivalent)
     * --------------------------------------------------------------------- */
    uint16_t steps;
    uint32_t raw = (50000UL / hz10);
    steps = (uint16_t)((raw / 3U) * 3U);          /* round down to multiple of 3 */
    if (steps < 3U)              steps = 3U;
    if (steps > SVPWM_MAX_STEPS) steps = (uint16_t)((SVPWM_MAX_STEPS / 3U) * 3U);

    /* -----------------------------------------------------------------------
     * Fill phase-A CCR table (mirrors F103 for-loop in sin_table_update)
     *   F103: sinM[i] = K_final * (0.87 + sin(theta) + 0.18*sin(3*theta))
     *                   with polarity inversion  → effective = K*(sin+0.18*sin3)
     *   F411: CCR[i]  = ARR_HALF  + amp*(sin(theta) + 0.18*sin(3*theta))
     *   theta uses the same 2.02 factor as F103 to ensure period wrap continuity.
     * --------------------------------------------------------------------- */
    for (uint16_t i = 0U; i < steps; i++)
    {
        float theta = SVPWM_PI * 2.02f * (float)i / (float)steps;
        float val   = (float)SVPWM_ARR_HALF
                    + amp * (sinf(theta) + 0.18f * sinf(3.0f * theta));

        /* Clamp to valid CCR range [0, ARR] */
        if (val < 0.0f)                val = 0.0f;
        if (val > (float)SVPWM_ARR)    val = (float)SVPWM_ARR;

        sinM_work[i] = (uint16_t)val;
    }

    /* -----------------------------------------------------------------------
     * Phase offsets — identical to F103 DMA1_Channel2_IRQHandler:
     *   int oA = TIM_STEPS / 3;
     *   int oB = oA;
     *   if (IsRev)  oB = oA + oA;   // B+1/3, C+2/3
     *   else        oA = oA + oA;   // B+2/3, C+1/3
     * --------------------------------------------------------------------- */
    uint16_t o = steps / 3U;
    uint16_t new_oA, new_oB;

    if (reverse)
    {
        new_oA = o;       /* phase B: +1/3 period (+120 deg) */
        new_oB = o + o;   /* phase C: +2/3 period (+240 deg) */
    }
    else
    {
        new_oA = o + o;   /* phase B: +2/3 period (+240 deg) */
        new_oB = o;       /* phase C: +1/3 period (+120 deg) */
    }

    /* Publish pending parameters for ISR to pick up at next period boundary */
    svpwm_next_steps = steps;
    svpwm_next_oA    = new_oA;
    svpwm_next_oB    = new_oB;
}

/* Public functions ----------------------------------------------------------*/

/**
 * @brief  Initialise SVPWM state. Call once at startup, before any other
 *         SVPWM function.  Parks all CCR registers at mid-point (zero
 *         differential output voltage).
 */
void SVPWM_Init(void)
{
    svpwm_steps      = 0U;
    svpwm_oA         = 0U;
    svpwm_oB         = 0U;
    svpwm_idx        = 0U;
    svpwm_running    = false;
    svpwm_hz10       = 0U;
    svpwm_reverse    = false;
    svpwm_need_apply = false;

    /* Park CCR registers at mid-point (zero differential output) */
    TIM1->CCR1 = SVPWM_ARR_HALF;
    TIM1->CCR2 = SVPWM_ARR_HALF;
    TIM1->CCR3 = SVPWM_ARR_HALF;
}

/**
 * @brief  Set output frequency and queue a waveform table rebuild.
 *
 *         Thread-safe: uses double-buffer + need_apply flag (same pattern as
 *         F103 NeedUpdateHz / DMA1_Channel2_IRQHandler).
 *
 *         The function spin-waits until any previously queued update has been
 *         consumed by the ISR (guarantees sinM_work[] is free to write).
 *         Guard on svpwm_running: if motor is stopped the ISR will never
 *         clear the flag, so the spin-wait is skipped when not running.
 *
 *         IMPORTANT: TIM1 Update interrupt (UIE) MUST be enabled (done by
 *         SVPWM_Start) for the ISR to run and clear svpwm_need_apply.
 *         If UIE=0 the spin-wait loops forever → IWDG reset in ~998 ms.
 *
 * @param  hz10  Desired frequency × 10.  Clamped to [SVPWM_MIN_HZ10, SVPWM_MAX_HZ10].
 */
void SVPWM_SetFrequency(uint16_t hz10)
{
    /* Clamp to supported range */
    if (hz10 < SVPWM_MIN_HZ10) hz10 = SVPWM_MIN_HZ10;
    if (hz10 > SVPWM_MAX_HZ10) hz10 = SVPWM_MAX_HZ10;

    svpwm_hz10 = hz10;

    /* Wait for any previously queued update to be consumed by the ISR.
     * ISR clears svpwm_need_apply at the period boundary after the swap.
     * Spin at most 1 / SVPWM_UPDATE_HZ = 200 µs at 5 kHz.               */
    while (svpwm_running && svpwm_need_apply)
    {
        /* Intentional spin — see function header for details */
    }

    /* Rebuild waveform table into sinM_work[] (slow FPU math — main only) */
    _rebuild_table(hz10, svpwm_reverse);

    /* Signal ISR to apply at the next period boundary.
     * Coherent on Cortex-M4 (no separate data cache without MPU regions). */
    svpwm_need_apply = true;
}

/**
 * @brief  Set rotation direction.
 *
 *         If the motor is running, the new phase sequence takes effect
 *         glitch-free at the next period boundary via SVPWM_SetFrequency().
 *         If already at the requested direction, this is a no-op.
 *
 * @param  reverse  false = forward (B+240 deg, C+120 deg)
 *                  true  = reverse (B+120 deg, C+240 deg)
 */
void SVPWM_SetDirection(bool reverse)
{
    if (svpwm_reverse == reverse) return;
    svpwm_reverse = reverse;

    if (svpwm_hz10 > 0U)
    {
        SVPWM_SetFrequency(svpwm_hz10);   /* Rebuild table with updated direction */
    }
}

/**
 * @brief  Enable TIM1 complementary PWM outputs and start modulation.
 *
 *         CRITICAL: HAL_TIM_PWM_Start() / HAL_TIMEx_PWMN_Start() do NOT
 *         enable the TIM1 Update interrupt (UIE in DIER).  This function
 *         explicitly enables UIE so TIM1_UP_TIM10_IRQHandler fires at 5 kHz
 *         and SVPWM_UpdateISR() can run.  Without this, svpwm_need_apply is
 *         never cleared and SVPWM_SetFrequency() spin-waits forever during
 *         the ramp, causing an IWDG reset in ~998 ms.
 *
 *         Prerequisite: SVPWM_SetFrequency() must be called before this.
 */
void SVPWM_Start(void)
{
    if (svpwm_hz10 == 0U) return;   /* Must call SetFrequency() first */

    svpwm_idx     = 0U;
    svpwm_running = true;

    /* Enable all three complementary channel pairs */
    HAL_TIM_PWM_Start    (&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start (&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start    (&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start (&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start    (&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start (&htim1, TIM_CHANNEL_3);

    /* Enable TIM1 Update interrupt (UIE) so SVPWM_UpdateISR() fires @ 5 kHz.
     * HAL_TIM_PWM_Start() intentionally omits this — we add it explicitly.  */
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
}

/**
 * @brief  Stop modulation and disable all TIM1 PWM outputs.
 *
 *         Sequence (mirrors F103 Stop(false)):
 *           1. Clear svpwm_running to gate the ISR immediately.
 *           2. Disable UIE so the ISR cannot overwrite the mid-point values.
 *           3. Park all CCR registers at ARR/2 (zero net voltage, safe state).
 *           4. Disable all six channel output enables.
 */
void SVPWM_Stop(void)
{
    svpwm_running = false;

    /* Disable Update interrupt before parking CCR so the ISR cannot
     * overwrite the mid-point values between our write and the next
     * Update event.                                                          */
    __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);

    /* Park CCR at mid-point before disabling (zero volts, safe state) */
    TIM1->CCR1 = SVPWM_ARR_HALF;
    TIM1->CCR2 = SVPWM_ARR_HALF;
    TIM1->CCR3 = SVPWM_ARR_HALF;

    /* Disable all channel outputs */
    HAL_TIM_PWM_Stop    (&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Stop (&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop    (&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Stop (&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop    (&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Stop (&htim1, TIM_CHANNEL_3);
}

/**
 * @brief  ISR step function — call from TIM1_UP_TIM10_IRQHandler.
 *
 *         Executes at 5 kHz (every RepCounter+1 = 2 TIM1 overflow events).
 *         Mirrors F103 DMA1_Channel2_IRQHandler:
 *           1. At period start (idx==0): check svpwm_need_apply flag →
 *              swap double-buffer pointers, apply new steps/offsets.
 *              (F103 equivalent: stop DMA, swap sinA/B/C arrays, restart DMA.)
 *           2. Look up CCR values for phases A, B, C with index offsets.
 *           3. Write directly to TIM1->CCR1/2/3 (preload → shadow latches
 *              on next Update event — identical latency to F103 DMA path).
 *           4. Advance step counter and wrap at table end.
 */
void SVPWM_UpdateISR(void)
{
    if (!svpwm_running) return;

    /* -------------------------------------------------------------------
     * Period-boundary: apply pending frequency/direction update.
     * Mirrors F103 DMA1_Channel2_IRQHandler begin:
     *   if (NeedUpdateHz) { TIM_Cmd(DISABLE); DMA_Cmd(..., DISABLE); ... }
     * Here we swap pointers instead of stopping peripherals — no glitch.
     * ------------------------------------------------------------------- */
    if ((svpwm_idx == 0U) && svpwm_need_apply)
    {
        /* Atomic pointer swap (single-word writes, no races — ISR only) */
        uint16_t *tmp  = sinM_live;
        sinM_live      = sinM_work;     /* promote work buffer to live       */
        sinM_work      = tmp;           /* old live buffer now free for main */

        svpwm_steps      = svpwm_next_steps;
        svpwm_oA         = svpwm_next_oA;
        svpwm_oB         = svpwm_next_oB;
        svpwm_need_apply = false;       /* release sinM_work to main context */
    }

    if (svpwm_steps == 0U) return;

    /* -------------------------------------------------------------------
     * Compute per-phase indices with circular offset wrap.
     * Mirrors F103:
     *   sinA[i]  =  sinM[i]
     *   sinB[i]  =  sinM[(i+oA) % TIM_STEPS]
     *   sinC[i]  =  sinM[(i+oB) % TIM_STEPS]
     * ------------------------------------------------------------------- */
    uint16_t iA = svpwm_idx;

    uint16_t iB = iA + svpwm_oA;
    if (iB >= svpwm_steps) iB -= svpwm_steps;

    uint16_t iC = iA + svpwm_oB;
    if (iC >= svpwm_steps) iC -= svpwm_steps;

    /* Write CCR preload registers (shadow applied on next Update event) */
    TIM1->CCR1 = sinM_live[iA];   /* Phase U (A) */
    TIM1->CCR2 = sinM_live[iB];   /* Phase V (B) */
    TIM1->CCR3 = sinM_live[iC];   /* Phase W (C) */

    /* Advance step counter — wrap at table end (mirrors DMA circular mode) */
    if (++svpwm_idx >= svpwm_steps) svpwm_idx = 0U;
}

/* Query helpers -------------------------------------------------------------*/

/**
 * @brief  Returns true while PWM outputs are active (motor running).
 * @retval bool  true = running, false = stopped.
 */
bool SVPWM_IsRunning(void)
{
    return svpwm_running;
}

/**
 * @brief  Returns the current frequency setting in Hz × 10.
 *         Returns 0 if SVPWM_SetFrequency() has not been called.
 * @retval uint16_t  Frequency × 10 (e.g. 500 for 50.0 Hz).
 */
uint16_t SVPWM_GetHz10(void)
{
    return svpwm_hz10;
}
