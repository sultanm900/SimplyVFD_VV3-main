/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define EM_STOP_Pin GPIO_PIN_13
#define EM_STOP_GPIO_Port GPIOC
#define EM_STOP_EXTI_IRQn EXTI15_10_IRQn
#define START_STOP_Pin GPIO_PIN_14
#define START_STOP_GPIO_Port GPIOC
#define START_STOP_EXTI_IRQn EXTI15_10_IRQn
#define NTC_Pin GPIO_PIN_0
#define NTC_GPIO_Port GPIOA
#define U_Current_Pin GPIO_PIN_1
#define U_Current_GPIO_Port GPIOA
#define V_Current_Pin GPIO_PIN_2
#define V_Current_GPIO_Port GPIOA
#define W_Current_Pin GPIO_PIN_3
#define W_Current_GPIO_Port GPIOA
#define Tso_Pin GPIO_PIN_4
#define Tso_GPIO_Port GPIOA
#define Soft_Start_Relay_Pin GPIO_PIN_2
#define Soft_Start_Relay_GPIO_Port GPIOB
#define Cooling_Fan_Pin GPIO_PIN_10
#define Cooling_Fan_GPIO_Port GPIOB
#define BKIN_Pin GPIO_PIN_12
#define BKIN_GPIO_Port GPIOB
#define LIN_Pin GPIO_PIN_13
#define LIN_GPIO_Port GPIOB
#define LINB14_Pin GPIO_PIN_14
#define LINB14_GPIO_Port GPIOB
#define LINB15_Pin GPIO_PIN_15
#define LINB15_GPIO_Port GPIOB
#define HIN_Pin GPIO_PIN_8
#define HIN_GPIO_Port GPIOA
#define HINA9_Pin GPIO_PIN_9
#define HINA9_GPIO_Port GPIOA
#define HINA10_Pin GPIO_PIN_10
#define HINA10_GPIO_Port GPIOA
#define CW_CCW_Pin GPIO_PIN_11
#define CW_CCW_GPIO_Port GPIOA
#define CW_CCW_EXTI_IRQn EXTI15_10_IRQn
#define ERROR_Pin GPIO_PIN_12
#define ERROR_GPIO_Port GPIOA
#define Nextion_TXD_Pin GPIO_PIN_6
#define Nextion_TXD_GPIO_Port GPIOB
#define Nextion_RXD_Pin GPIO_PIN_7
#define Nextion_RXD_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* ═══════════════════════════════════════════════════════════════════════════
 * BENCH TEST MODE — compile-time protection bypass
 * ═══════════════════════════════════════════════════════════════════════════
 *
 *  BENCH_TEST_MODE  1U → bench/lab testing  (selected bypasses active)
 *                   0U → production         (ALL protections fully active,
 *                                            bypass flags have zero effect)
 *
 *  When BENCH_TEST_MODE = 0U the compiler eliminates ALL bypass code.
 *  No runtime overhead, no accidental bypass in the field.
 *
 *  ┌────────────────────────┬───────┬────────────────────────────────────────┐
 *  │ Flag                   │ Value │ Bypasses                               │
 *  ├────────────────────────┼───────┼────────────────────────────────────────┤
 *  │ BENCH_BYPASS_NTC       │  1U   │ NTC thermistor overtemperature         │
 *  │ BENCH_BYPASS_TSO       │  1U   │ IPM Tso overtemperature                │
 *  │ BENCH_BYPASS_OCP       │  1U   │ Phase current OCP (software)           │
 *  │ BENCH_BYPASS_AWD       │  1U   │ ADC Analog Watchdog fault              │
 *  │ BENCH_BYPASS_EMSTOP    │  1U   │ EM_STOP button (PC15 / PA12)           │
 *  │ BENCH_BYPASS_BKIN      │  1U   │ TIM1 BREAK / IPM nFault (PB12)        │
 *  │                        │       │  • Clears BDTR.BKE (hardware BREAK off)│
 *  │                        │       │  • PB12 reconfigured: INPUT + PULLUP   │
 *  │                        │       │  • HAL_TIMEx_BreakCallback neutralised │
 *  │                        │       │  Use ONLY on bench without IPM power   │
 *  └────────────────────────┴───────┴────────────────────────────────────────┘
 *  Set individual flag to 0U to keep that protection active during testing.
 *
 *  BENCH_BYPASS_BKIN is needed whenever the IPM is not powered: nFault is
 *  open-collector and defaults LOW (no pull-up on PB12), which fires TIM1
 *  BREAK within milliseconds of startup.  Set to 0U when the full IPM is
 *  powered and nFault is expected to be HIGH (normal operation).
 *
 *  PC13 → R23(0Ω) → PB12 software kill (ERROR_FAULT macro) is ALWAYS active
 *  regardless of BENCH_BYPASS_BKIN — the LED and app-level fault path remain
 *  intact in all modes.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define BENCH_TEST_MODE      1U   /* 1U = bench testing  |  0U = production  */

#define BENCH_BYPASS_NTC     1U   /* 1U = skip NTC OTP check                 */
#define BENCH_BYPASS_TSO     1U   /* 1U = skip Tso OTP check                 */
#define BENCH_BYPASS_OCP     1U   /* 1U = skip phase current OCP check       */
#define BENCH_BYPASS_AWD     1U   /* 1U = skip ADC Analog Watchdog fault      */
#define BENCH_BYPASS_EMSTOP  1U   /* 1U = skip EM_STOP button fault          */
#define BENCH_BYPASS_BKIN    1U   /* 1U = disable TIM1 BREAK input (PB12)    */
                                  /*      Set 0U when IPM is powered          */

/* Convenience: protection IS compiled in when this evaluates to 1           */
#define PROT_NTC_ON    (!(BENCH_TEST_MODE && BENCH_BYPASS_NTC))
#define PROT_TSO_ON    (!(BENCH_TEST_MODE && BENCH_BYPASS_TSO))
#define PROT_OCP_ON    (!(BENCH_TEST_MODE && BENCH_BYPASS_OCP))
#define PROT_AWD_ON    (!(BENCH_TEST_MODE && BENCH_BYPASS_AWD))
#define PROT_EMSTOP_ON (!(BENCH_TEST_MODE && BENCH_BYPASS_EMSTOP))
#define PROT_BKIN_ON   (!(BENCH_TEST_MODE && BENCH_BYPASS_BKIN))

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
