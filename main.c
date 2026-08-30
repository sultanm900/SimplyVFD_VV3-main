/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STGIB15CH60TS-L Variable Frequency Drive — Main Application
  *                   STM32F411ECU @ 100 MHz
  *
  * ── Button inputs ──────────────────────────────────────────────────────────
  *  PC14  START_STOP   EXTI15_10 ↓  Dual-function toggle:
  *                                    IDLE    → Start motor (ramp up)
  *                                    RUNNING → Stop motor  (ramp down)
  *                                    FAULT   → Clear fault (return to IDLE)
  *  PC15  EM_STOP      EXTI15_10 ↓  Emergency stop (sets flag_fault)
  *  PA12  EM_STOPA12   EXTI15_10 ↓  Emergency stop alternate (sets flag_fault)
  *  PB12  BKIN         TIM1 BREAK   Hardware break — driven by PC13 via R23(0Ω)
  *                                   or by IPM nFault directly (sets flag_fault)
  *
  * ── Outputs ────────────────────────────────────────────────────────────────
  *  PC13  ERROR/Status  BKIN drive (R23→PB12) + Status LED (R25→LED1→GND)
  *                       PC13 HIGH → OK  (BKIN off, LED off)
  *                       PC13 LOW  → Fault (BKIN on, LED on, PWM dead in ns)
  *  PB2   Soft_Start_Relay          DC-bus pre-charge relay (active HIGH)
  *  PB10  Cooling_Fan               Cooling fan (active HIGH)
  *
  * ── ADC1 (DMA circular, triggered by TIM1_CC1 falling edge) ───────────────
  *  PA0   NTC            ADC1_IN0   NTC thermistor
  *  PA1   U_Current      ADC1_IN1   Phase U current sense
  *  PA2   V_Current      ADC1_IN2   Phase V current sense
  *  PA3   W_Current      ADC1_IN3   Phase W current sense
  *  PA4   Tso            ADC1_IN4   IPM temperature sense output
  *
  * ── IMMUTABLE RULE — ERROR_Pin (PC13) / BKIN Logic — DO NOT MODIFY ────────
  *
  *  Convention (BKIN active LOW, AutomaticOutput=DISABLE):
  *
  *    PC13 HIGH  →  Everything OK    →  BKIN deasserted  →  MOE=1  →  PWM ON
  *    PC13 LOW   →  Any fault        →  BKIN asserted    →  MOE=0  →  PWM DEAD (instant)
  *
  *  Hardware path (from SCH_V2.pdf):
  *    PC13 ──R23(0Ω)──► PB12 (TIM1_BKIN, AF1)   [hardware kill, nanoseconds]
  *    PC13 ──R25(1kΩ)── LED1 (Status_Led) ── GND [fault indicator, sink drive]
  *
  *  Protection is hardware-enforced: ERROR_FAULT() kills all 6 PWM outputs
  *  in nanoseconds via BDTR.MOE=0, independent of CPU state.
  *  AutomaticOutput=DISABLE — MOE never self-restores; explicit re-arm
  *  required (ERROR_OK() + TIM_FLAG_BREAK clear + __HAL_TIM_MOE_ENABLE()).
  *
  *  Fault sources → flag_fault = true (ISRs never call ERROR_FAULT() directly):
  *    Phase 1 : EM_STOP button (PC15 / PA12, EXTI callback)
  *    Phase 2 : AWD callback (OCP), HAL_TIMEx_BreakCallback (nFault/IPM)
  *    Phase 3 : CheckProtections() — software OVP/UVLO/TSD (main loop)
  *
  *  Bench-test note (BENCH_BYPASS_BKIN):
  *    When IPM is not powered, nFault is open-collector LOW (no pull-up on
  *    PB12), firing TIM1 BREAK immediately.  BENCH_BYPASS_BKIN clears
  *    BDTR.BKE and reconfigures PB12 as INPUT+PULLUP so the unpowered IPM
  *    does not kill the bench test.  ERROR_FAULT()/ERROR_OK() macros and
  *    the LED remain fully functional in all modes.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "svpwm.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/**
 * Application state machine:
 *   APP_IDLE    – Motor stopped, waiting for START command.
 *   APP_RUNNING – Motor energised (ramp-up or steady-state).
 *   APP_FAULT   – Fault detected; LED on (via PC13), motor stopped.
 *                 Press START_STOP once to clear fault → APP_IDLE.
 *                 Press START_STOP again to restart motor.
 */
typedef enum
{
    APP_IDLE    = 0,
    APP_RUNNING,
    APP_FAULT
} AppState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ── IMMUTABLE: Hardware protection macros (PC13 → R23 → PB12 BKIN) ───────
 * ERROR_FAULT(): PC13 LOW  → BKIN fires → MOE=0 → all 6 PWM dead (ns)
 *                           + LED1 on  (PC13 sink through R25)
 * ERROR_OK()  : PC13 HIGH → BKIN deasserted (MOE stays 0 until re-armed)
 *                           + LED1 off
 * Call ERROR_FAULT() / ERROR_OK() from main loop ONLY — never from ISR.    */
#define ERROR_FAULT()  HAL_GPIO_WritePin(ERROR_GPIO_Port, ERROR_Pin, GPIO_PIN_RESET)
#define ERROR_OK()     HAL_GPIO_WritePin(ERROR_GPIO_Port, ERROR_Pin, GPIO_PIN_SET)

/* ── Frequency parameters (unit: Hz × 10) ─────────────────────────────────*/
#define APP_TARGET_HZ10     500U    /* Nominal output frequency  : 50.0 Hz  */
#define APP_START_HZ10       50U    /* Ramp-start frequency      :  5.0 Hz  */
#define APP_RAMP_STEP_HZ10    5U    /* Frequency step per ramp tick          */
#define APP_RAMP_DELAY_MS    40U    /* ms per step  (40 ms × 90 steps ≈ 3.6 s ramp) */

/* ── ADC1 DMA buffer layout ────────────────────────────────────────────────*/
#define ADC1_CH_COUNT       5U
#define ADC_IDX_NTC         0U      /* PA0 — NTC thermistor                  */
#define ADC_IDX_U_CURRENT   1U      /* PA1 — Phase U current sense           */
#define ADC_IDX_V_CURRENT   2U      /* PA2 — Phase V current sense           */
#define ADC_IDX_W_CURRENT   3U      /* PA3 — Phase W current sense           */
#define ADC_IDX_TSO         4U      /* PA4 — IPM temperature (Tso)           */

/* ── Software protection thresholds (ADC counts, 12-bit, 3.3 V ref) ───────*/
#define NTC_OTP_ADC      700U   /* NTC ADC < 700  → overtemperature (low = hot) */
#define TSO_OTP_ADC     3800U   /* Tso ADC > 3800 → IPM overtemperature         */
#define PHASE_OCP_ADC   3500U   /* Phase current ADC > 3500 → overcurrent       */

/* ── Button debounce ───────────────────────────────────────────────────────*/
#define BTN_DEBOUNCE_MS     200U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static volatile AppState_t app_state = APP_IDLE;
static volatile bool req_start  = false;
static volatile bool req_stop   = false;
static volatile bool flag_fault = false;
static volatile uint16_t adc1_dma_buf[ADC1_CH_COUNT];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_Start         (void);
static void App_Stop          (bool ramp_down);
static void App_EmergencyStop (void);
static void App_SetCoolingFan (bool on);
static void CheckProtections  (void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */

/* ── Bench-test: disable TIM1 hardware BREAK input ──────────────────────────
 * BENCH_BYPASS_BKIN = 1U:
 *   Without the IPM powered, nFault is open-collector LOW (no external
 *   pull-up on PB12).  This drives PB12 LOW → TIM1 BREAK fires instantly
 *   → MOE=0 → HAL_TIMEx_BreakCallback → flag_fault before the motor starts.
 *
 *   Fix: clear BDTR.BKE (hardware BREAK input disabled) and reconfigure
 *   PB12 as GPIO INPUT + PULLUP so the floating/LOW nFault is ignored.
 *   The ERROR_FAULT() / PC13 software kill path remains fully functional.
 *
 * BENCH_BYPASS_BKIN = 0U (or BENCH_TEST_MODE = 0U):
 *   This block compiles away entirely — zero overhead in production.        */
#if BENCH_TEST_MODE && BENCH_BYPASS_BKIN
    TIM1->BDTR &= ~TIM_BDTR_BKE;           /* Disable hardware BREAK input  */
    {
        GPIO_InitTypeDef bkin_bench = {0};
        bkin_bench.Pin  = BKIN_Pin;
        bkin_bench.Mode = GPIO_MODE_INPUT;
        bkin_bench.Pull = GPIO_PULLUP;      /* Hold PB12 HIGH when nFault=Z  */
        HAL_GPIO_Init(BKIN_GPIO_Port, &bkin_bench); /* Override AF1 config   */
    }
#endif
/* ─────────────────────────────────────────────────────────────────────────── */

  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_IWDG_Init();

    SVPWM_Init();

    HAL_ADC_Start_DMA(&hadc1,
                      (uint32_t *)adc1_dma_buf,
                      ADC1_CH_COUNT);

    App_SetCoolingFan(false);
    HAL_GPIO_WritePin(Soft_Start_Relay_GPIO_Port,
                      Soft_Start_Relay_Pin, GPIO_PIN_RESET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
        CheckProtections();

        if (flag_fault && (app_state != APP_FAULT))
        {
            flag_fault = false;
            req_start  = false;
            req_stop   = false;
            App_EmergencyStop();
        }
        else if (req_stop)
        {
            req_stop = false;
            if (app_state == APP_RUNNING)
                App_Stop(true);
        }
        else if (req_start)
        {
            req_start = false;
            if (app_state == APP_IDLE)
            {
                App_Start();
            }
            else if (app_state == APP_FAULT)
            {
                flag_fault = false;   /* Clear accumulated ISR fault flags set during APP_FAULT */
                ERROR_OK();
                app_state = APP_IDLE;
            }
        }

        App_SetCoolingFan(app_state == APP_RUNNING);
        HAL_IWDG_Refresh(&hiwdg);
        HAL_Delay(10U);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */


/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ============================================================================
 * CheckProtections — software OTP / OCP (called every 10 ms from main loop).
 *
 * Each check is individually gated by its compile-time bypass flag.
 * When BENCH_TEST_MODE = 0U the compiler removes all #if-false blocks;
 * the production binary is identical to a build with no bench code at all.
 *
 *   PROT_NTC_ON    = !(BENCH_TEST_MODE && BENCH_BYPASS_NTC)
 *   PROT_TSO_ON    = !(BENCH_TEST_MODE && BENCH_BYPASS_TSO)
 *   PROT_OCP_ON    = !(BENCH_TEST_MODE && BENCH_BYPASS_OCP)
 * ========================================================================== */
static void CheckProtections(void)
{
    if (app_state != APP_RUNNING) return;

    /* Snapshot — one volatile read per element (DMA may update asynchronously) */
    uint16_t ntc = adc1_dma_buf[ADC_IDX_NTC];
    uint16_t tso = adc1_dma_buf[ADC_IDX_TSO];
    uint16_t iu  = adc1_dma_buf[ADC_IDX_U_CURRENT];
    uint16_t iv  = adc1_dma_buf[ADC_IDX_V_CURRENT];
    uint16_t iw  = adc1_dma_buf[ADC_IDX_W_CURRENT];

#if PROT_NTC_ON
    /* NTC: low ADC count = high temperature (NTC characteristic) */
    if (ntc < NTC_OTP_ADC)
    {
        flag_fault = true;
        return;
    }
#endif

#if PROT_TSO_ON
    /* IPM Tso: high ADC count = overtemperature */
    if (tso > TSO_OTP_ADC)
    {
        flag_fault = true;
        return;
    }
#endif

#if PROT_OCP_ON
    /* Phase currents: trip on overcurrent in any phase */
    if ((iu > PHASE_OCP_ADC) || (iv > PHASE_OCP_ADC) || (iw > PHASE_OCP_ADC))
    {
        flag_fault = true;
    }
#endif
}

/* ============================================================================
 * HAL_GPIO_EXTI_Callback — START_STOP and EM_STOP buttons (EXTI15_10).
 *
 * START_STOP (PC14): debounced toggle — sets req_start or req_stop depending
 *                    on the current application state.
 * EM_STOP (PC15) / EM_STOPA12 (PA12): sets flag_fault immediately.
 *                    Gated by PROT_EMSTOP_ON for bench testing.
 * ========================================================================== */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == START_STOP_Pin)
    {
        static uint32_t last_tick = 0U;
        uint32_t now = HAL_GetTick();
        if ((now - last_tick) < BTN_DEBOUNCE_MS) return;
        last_tick = now;

        switch (app_state)
        {
            case APP_IDLE:    req_start = true; break;
            case APP_RUNNING: req_stop  = true; break;
            case APP_FAULT:   req_start = true; break;
            default:                            break;
        }
    }
    else if ((GPIO_Pin == EM_STOP_Pin) || (GPIO_Pin == EM_STOP_Pin))
    {
#if PROT_EMSTOP_ON
        flag_fault = true;
#endif
    }
}

/* ============================================================================
 * HAL_TIMEx_BreakCallback — TIM1 Break event (IPM nFault / BKIN).
 *
 * Sets flag_fault so the main loop calls App_EmergencyStop().
 * ISRs must never call ERROR_FAULT() directly — only the main loop may do so.
 *
 * Gated by PROT_BKIN_ON:
 *   Production (BENCH_TEST_MODE=0U):  always active — any BKIN event is fatal.
 *   Bench (BENCH_BYPASS_BKIN=1U):     compiled away — BDTR.BKE is also cleared
 *                                      at startup so this callback never fires.
 * ========================================================================== */
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
#if PROT_BKIN_ON
        flag_fault = true;
#endif
    }
}

/* ============================================================================
 * HAL_ADC_LevelOutOfWindowCallback — ADC Analog Watchdog (AWD) event.
 *
 * Fires when the NTC channel (ADC1_IN0) moves outside the AWD window
 * [700, 3900], providing a fast hardware-assisted overtemperature trip.
 * Sets flag_fault; the main loop handles the fault response.
 * Gated by PROT_AWD_ON for bench testing.
 * ========================================================================== */
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
#if PROT_AWD_ON
        flag_fault = true;
#endif
    }
}

/* ============================================================================
 * App_Start — DC-bus pre-charge, BKIN re-arm, frequency ramp-up sequence.
 *
 * Sequence:
 *   1. Assert Soft_Start_Relay (pre-charge DC bus, 300 ms with WDG refresh).
 *   2. Re-arm TIM1 MOE (clear BREAK flag, assert MOE=1) via ERROR_OK().
 *   3. Start SVPWM at APP_START_HZ10 (5 Hz), transition to APP_RUNNING.
 *   4. Ramp frequency in steps of APP_RAMP_STEP_HZ10 every APP_RAMP_DELAY_MS
 *      until APP_TARGET_HZ10 is reached or a fault/stop request interrupts.
 * ========================================================================== */
static void App_Start(void)
{
    HAL_GPIO_WritePin(Soft_Start_Relay_GPIO_Port,
                      Soft_Start_Relay_Pin, GPIO_PIN_SET);
    for (uint8_t i = 0U; i < 30U; i++)
    {
        if (flag_fault) { App_Stop(false); return; }
        HAL_IWDG_Refresh(&hiwdg);
        HAL_Delay(10U);
    }

    ERROR_OK();
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    __HAL_TIM_MOE_ENABLE(&htim1);

    SVPWM_SetDirection(false);
    SVPWM_SetFrequency(APP_START_HZ10);
    SVPWM_Start();
    App_SetCoolingFan(true);
    app_state = APP_RUNNING;

    for (uint16_t hz = (uint16_t)(APP_START_HZ10 + APP_RAMP_STEP_HZ10);
         hz <= APP_TARGET_HZ10;
         hz = (uint16_t)(hz + APP_RAMP_STEP_HZ10))
    {
        if (flag_fault || req_stop) break;
        SVPWM_SetFrequency(hz);
        HAL_IWDG_Refresh(&hiwdg);
        HAL_Delay(APP_RAMP_DELAY_MS);
    }
}

/* ============================================================================
 * App_Stop — controlled or immediate motor de-energisation.
 *
 * @param ramp_down  true  = ramp frequency down to APP_START_HZ10 before
 *                           stopping (normal stop — smooth deceleration).
 *                   false = stop immediately without ramp (fault path).
 * ========================================================================== */
static void App_Stop(bool ramp_down)
{
    if (ramp_down)
    {
        uint16_t hz = SVPWM_GetHz10();
        while (hz > APP_START_HZ10)
        {
            if (flag_fault) break;
            hz = (hz > APP_RAMP_STEP_HZ10)
                 ? (uint16_t)(hz - APP_RAMP_STEP_HZ10)
                 : APP_START_HZ10;
            SVPWM_SetFrequency(hz);
            HAL_IWDG_Refresh(&hiwdg);
            HAL_Delay(APP_RAMP_DELAY_MS);
        }
    }

    SVPWM_Stop();
    HAL_Delay(100U);
    HAL_GPIO_WritePin(Soft_Start_Relay_GPIO_Port,
                      Soft_Start_Relay_Pin, GPIO_PIN_RESET);
    App_SetCoolingFan(false);
    ERROR_OK();
    app_state = APP_IDLE;
}

/* ============================================================================
 * App_EmergencyStop — immediate fault cutoff.
 *
 * IMMUTABLE RULE: ERROR_FAULT() is called first so that PC13 goes LOW,
 * which propagates through R23(0Ω) to PB12 (TIM1_BKIN) within nanoseconds,
 * setting BDTR.MOE=0 and killing all 6 PWM outputs before any software
 * path executes.  Only after the hardware kill is the software cleaned up.
 * ========================================================================== */
static void App_EmergencyStop(void)
{
    ERROR_FAULT();          /* PC13 LOW → BKIN → MOE=0 → all PWM dead (ns) */
    SVPWM_Stop();
    HAL_GPIO_WritePin(Soft_Start_Relay_GPIO_Port,
                      Soft_Start_Relay_Pin, GPIO_PIN_RESET);
    App_SetCoolingFan(false);
    app_state = APP_FAULT;
}

/* ============================================================================
 * App_SetCoolingFan — control the cooling fan output (PB10).
 *
 * @param on  true  = fan ON  (GPIO_PIN_SET  → active HIGH)
 *            false = fan OFF (GPIO_PIN_RESET → inactive)
 * ========================================================================== */
static void App_SetCoolingFan(bool on)
{
    HAL_GPIO_WritePin(Cooling_Fan_GPIO_Port, Cooling_Fan_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();
    ERROR_FAULT();
    while (1) {}
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
    (void)file;
    (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
