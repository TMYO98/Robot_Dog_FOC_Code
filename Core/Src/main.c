/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "AS5147P.h"
#include "sine_lut.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ENC_FULL_SPIN  16384u
#define PWM_ARR        1199      /* TIM1 period: CCR 0..1199 = 0..100 % duty */
#define PWM_HALF       600       /* 50 % duty = 0 V average on a phase */
#define VBUS_MV        6000      /* supply voltage in mV */
#define SQRT3_2_Q15    28378     /* sqrt(3)/2 in Q15 */
#define OL_V_MAX_MV    500       /* safety clamp on the open-loop voltage */
#define ENC_DIR       (+1)
#define POLE_PAIRS    7u
#define ENC_OFFSET    26406u
// these are to find the enc_offset
/*
 * Offset:
1. ol_step = 0, set ol_theta = 0 from the debugger, ol_v_mv = 150. The rotor snaps to electrical 0°.
2. Read enc_angle (call it m).
3. offset = (uint16_t)(m_dir × 4 × 7), where m_dir = m if the direction is +1, or 16384 − m if it's −1.
4. Repeat with ol_theta set to 0x40000000 (90°), 0x80000000 (180°) and 0xC0000000 (270°). Subtract 16384,
32768 and 49152 respectively from each result, then average the four.
┌──────────────┬──────┬────────┬───────────┬──────────────────┬────────┐
│      θ       │  m   │ m × 28 │ mod 65536 │       − θ        │ Offset │
├──────────────┼──────┼────────┼───────────┼──────────────────┼────────┤
│ 0° (0)       │ 5520 │ 154560 │ 23488     │ − 0              │ 23488  │
├──────────────┼──────┼────────┼───────────┼──────────────────┼────────┤
│ 90° (16384)  │ 6132 │ 171696 │ 40624     │ − 16384          │ 24240  │
├──────────────┼──────┼────────┼───────────┼──────────────────┼────────┤
│ 180° (32768) │ 6755 │ 189140 │ 58068     │ − 32768          │ 25300  │
├──────────────┼──────┼────────┼───────────┼──────────────────┼────────┤
│ 270° (49152) │ 7315 │ 204820 │ 8212      │ − 49152, + 65536 │ 24596  │
└──────────────┴──────┴────────┴───────────┴──────────────────┴────────┘
Average = 24406, which is 134.1° electrical. The four values spread about ±900 around the average (±5° electrical),
mostly from cogging pulling the rotor slightly off each target.
Averaging over four angles takes most of that out.
*/
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
AS5147P_Handle_t AS5147P_handle_1;
AS5147P_fast_Position_t pos;
volatile uint32_t global_ccr = 0;
volatile uint32_t global_ccr_offset[3] = {0,0,0};
/* For debugging, watch g_foc_fast (foc_fast.h) in Live Expressions: currents,
 * encoder angle/position, faults and loop timing are all there. */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile int32_t ol_v_mv  = 0;   /* voltage amplitude in mV: start 0, then ~100 */
volatile int32_t ol_step  = 0;   /* angle step per tick: 214748 = 1 electrical rev/s */
static  uint32_t ol_theta = 0;   /* angle accumulator, 2^32 = one electrical turn */
volatile int16_t angle_err = 0;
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
  MX_SPI1_Init();
  MX_ADC_Init();
  MX_TIM1_Init();
//  MX_CAN_Init();
  /* USER CODE BEGIN 2 */
  AS5147P_Init(&AS5147P_handle_1, &hspi1, CS1_GPIO_Port, CS1_Pin);

  AS5147P_FastInit(&AS5147P_handle_1, &pos);
  __HAL_RCC_DBGMCU_CLK_ENABLE();
  DBGMCU->APB2FZ |= DBGMCU_APB2_FZ_DBG_TIM1_STOP; // this needs to be after enabling DBGMCU, if not, ignored

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);



//  CanProto_Init(FocControl_GetCanId());
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI14|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI48;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance != TIM1)
	{
		return;
	}
	CS2_GPIO_Port->BSRR = CS2_Pin;
	AS5147P_FastStart(&AS5147P_handle_1); // first thing to do is encoder!!
	ol_theta += (uint32_t)ol_step; // advancing the angle
	const uint16_t theta = (uint16_t)(ol_theta >> 16); // ditching low bits to make it compatible with table
	int32_t v = ol_v_mv;
	// clamping
	if (v > OL_V_MAX_MV)
	{
		v = OL_V_MAX_MV;
	}
	if (v < 0)
	{
		v = 0;
	}
    //Inverse Park with vd = v, vq = 0: rotate the vector to angle theta
    const int32_t valpha = (v * cos_q15(theta)) >> 15;
    const int32_t vbeta  = (v * sin_q15(theta)) >> 15;

    //Inverse Clarke: alpha/beta -> three phase voltages 120 deg apart, 'cause well 3 coils right
    // the sum of the 3 must be zero
    /*
    ┌───────┬─────┬────────────────┐
    │ Angle │ cos │      sin       │
    ├───────┼─────┼────────────────┤
    │ 0°    │ 1   │ 0              │
    ├───────┼─────┼────────────────┤
    │ 120°  │ −½  │ +√3/2 ≈ +0.866 │
    ├───────┼─────┼────────────────┤
    │ 240°  │ −½  │ −√3/2 ≈ −0.866 │
    └───────┴─────┴────────────────┘
    this will will ensure the angles are separated 120 degrees
    */

    const int32_t t  = (vbeta * SQRT3_2_Q15) >> 15; // undoes the scalling
    int32_t va = valpha;
    int32_t vb = -valpha / 2 + t;
    int32_t vc = -valpha / 2 - t;

    //shift all three so they're centred between min and max, gets the min and max of all 3
    int32_t vmax = va, vmin = va;
    if (vb > vmax)
    {
    	vmax = vb;
    }
    if (vb < vmin)
    {
    	vmin = vb;
    }
    if (vc > vmax) {
    	vmax = vc;
    }
    if (vc < vmin)
    {
    	vmin = vc;
    }
    // this is to center them around 0 to give room so all can give full voltage
    const int32_t off = -(vmax + vmin) / 2;
    va += off;
    vb += off;
    vc += off;

    // compare counts, starting from PWM half, then decide what voltage to apply
    int32_t ca = PWM_HALF + (va * (PWM_ARR + 1)) / VBUS_MV;
    int32_t cb = PWM_HALF + (vb * (PWM_ARR + 1)) / VBUS_MV;
    int32_t cc = PWM_HALF + (vc * (PWM_ARR + 1)) / VBUS_MV;
    if (ca < 0) { ca = 0; } else if (ca > PWM_ARR) { ca = PWM_ARR; }
    if (cb < 0) { cb = 0; } else if (cb > PWM_ARR) { cb = PWM_ARR; }
    if (cc < 0) { cc = 0; } else if (cc > PWM_ARR) { cc = PWM_ARR; }

    /* 7. Write the duties (preloaded: take effect at the next update) */
    TIM1->CCR1 = (uint32_t)ca;
    TIM1->CCR2 = (uint32_t)cb;
    TIM1->CCR3 = (uint32_t)cc;

    uint16_t m;
    if (AS5147P_FastFinish(&AS5147P_handle_1, &m) == AS5147P_FAST_OK && pos.enc_skip == 0)
    {
      if (!pos.enc_valid)
      {
    	  pos.enc_prev = m;
    	  pos.pos_raw = m;
    	  pos.enc_valid = 1;
      }
      int32_t d = (int32_t)m - (int32_t)pos.enc_prev;  /* change since last tick */
      if (d > 8192)
      {
    	  d -= 16384; /* crossed 16383 -> 0 */
      }
      if (d < -8192)
      {
    	  d += 16384; /* crossed 0 -> 16383 */
      }
      pos.pos_raw += d;
      pos.enc_prev = m;
      pos.enc_angle = m;
    }
    else if (pos.enc_skip) // this to clean the first 2 trash responses from init
    {
    	pos.enc_skip--;
    }
    else {
    	pos.enc_errors++;
    }

    const uint32_t m_dir = (ENC_DIR > 0) ? pos.enc_prev : ( ENC_FULL_SPIN - pos.enc_prev);
    const uint16_t theta_enc = (uint16_t)(m_dir * 4u * POLE_PAIRS - ENC_OFFSET);
    angle_err = (int16_t)(theta_enc - theta);
    CS2_GPIO_Port->BRR = CS2_Pin;                  /* PB8 low: end of timing pulse */
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
//  FocFast_EmergencyOff();   /* gates to idle first: never leave the bridge switching */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
