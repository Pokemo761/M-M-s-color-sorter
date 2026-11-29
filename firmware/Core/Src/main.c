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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "tcs34725.h" // add this from the file
#include <stdio.h> // add this from the file
#include "servo.h" // add this from the files
#include "sorter_config.h" // add this to the file
#include "color_classify.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TEST_STIR_CHUTE  0   /* turn the auto test OFF */
#define CAL_CHUTE        0   /* 1 = aim the chute with the keyboard */
#define SENSOR_TEST      1   /* 1 = print color readings while the feeder runs */
#define STIR_ON          1   /* 1 = top stirrer servo swings while the feeder runs */
#define CAL_FEED         0   /* 1 = aim the feeder at the sensor with the keyboard */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
   /* 1 = stirrer+chute test ON, 0 = OFF */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* chute cup for each color: red, orange, yellow, green, blue, brown */
static const uint8_t CUP_OF[6] = { 0, 4, 3, 1, 2, 5 };
static const char *COL_NAME[8] = { "RED", "ORANGE", "YELLOW", "GREEN", "BLUE", "BROWN", "EMPTY", "UNKNOWN" };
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
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  servo_init(&htim3);
  servo_set(SERVO_FEED, FEED_US_LOAD);   /* start at the safe LOAD position */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */



	    static uint32_t t_servo = 0;
	    uint32_t now = HAL_GetTick();
	#if STIR_ON
			static uint32_t t_stir2 = 0;
			static uint8_t  s2 = 0;
			if (now - t_stir2 >= 600) {                 /* swing every 0.6 s */
				t_stir2 = now; s2 ^= 1;
				servo_set(SERVO_STIR, s2 ? STIR_US_REST + STIR_US_SWING : STIR_US_REST - STIR_US_SWING);
			}
	#endif
	    /* ONE servo_update for all three servos, every 10 ms */
			if (now - t_servo >= 10) { t_servo = now; servo_update(); }

	    /* ---- FEEDER: your wiggle sequence (unchanged) ---- */
	    static const uint16_t seq[] = {
	        FEED_US_LOAD,
	        FEED_US_WIGGLE, FEED_US_LOAD,
	        FEED_US_WIGGLE, FEED_US_LOAD,
	        FEED_US_WIGGLE, FEED_US_LOAD,
	        FEED_US_WIGGLE, FEED_US_LOAD,
	        FEED_US_WIGGLE, FEED_US_LOAD,
	        FEED_US_MEAS, FEED_US_REL };
			static uint8_t  si = 0;
			static uint8_t  at_meas = 0;
			static uint32_t t_next = 0;
			if (!CAL_FEED && now >= t_next && servo_arrived(SERVO_FEED)) {
				uint16_t target = seq[si];
				servo_set(SERVO_FEED, target);
				at_meas = (target == FEED_US_MEAS);
				t_next = now + (target == FEED_US_MEAS ? 2500 : (target == FEED_US_REL ? 1200 : 250));

	        si = (si + 1) % (sizeof seq / sizeof seq[0]);
	    }
			#if CAL_FEED
						static uint16_t fcal = FEED_US_MEAS;        /* start from the current guess */
						uint8_t fch;
						if (HAL_UART_Receive(&huart2, &fch, 1, 0) == HAL_OK) {
							if (fch == '[') fcal -= 10;             /* small step */
							else if (fch == ']') fcal += 10;
							else if (fch == '{') fcal -= 40;        /* big step */
							else if (fch == '}') fcal += 40;
							if (fcal < 600)  fcal = 600;            /* safety limits */
							if (fcal > 2500) fcal = 2500;
							servo_set(SERVO_FEED, fcal);
							char fm[40]; int fn = snprintf(fm, sizeof fm, "FEED = %u us\r\n", fcal);
							HAL_UART_Transmit(&huart2, (uint8_t *)fm, fn, 50);
						}
			#endif

	#if TEST_STIR_CHUTE

	    static uint32_t t_stir = 0, t_chute = 0;
	    static uint8_t  s = 0, c = 0;
	    static const uint16_t cups[6] = CHUTE_US_INIT;

	#if CAL_CHUTE
		static uint16_t cal[6] = CHUTE_US_INIT;   /* start from the guesses */
		static uint8_t  cup = 0;
		uint8_t ch;
		if (HAL_UART_Receive(&huart2, &ch, 1, 0) == HAL_OK) {   /* 0 = don't wait */
			if (ch >= '0' && ch <= '5') cup = ch - '0';          /* pick cup 0..5 */
			else if (ch == '[') cal[cup] -= 10;                  /* small step left  */
			else if (ch == ']') cal[cup] += 10;                  /* small step right */
			else if (ch == '{') cal[cup] -= 50;                  /* big step left    */
			else if (ch == '}') cal[cup] += 50;                  /* big step right   */
			if (cal[cup] < 600)  cal[cup] = 600;                 /* safety limits    */
			if (cal[cup] > 2400) cal[cup] = 2400;
			servo_set(SERVO_CHUTE, cal[cup]);

			char m[96];
			int n = snprintf(m, sizeof m, "cup %u = %u us   ALL: { %u, %u, %u, %u, %u, %u }\r\n",
							 cup, cal[cup], cal[0], cal[1], cal[2], cal[3], cal[4], cal[5]);
			HAL_UART_Transmit(&huart2, (uint8_t *)m, n, 50);
		}
#endif

	    /* TOP: stirrer swings left/right every 0.6 s */
	    if (now - t_stir >= 600) {
	        t_stir = now; s ^= 1;
	        servo_set(SERVO_STIR, s ? STIR_US_REST + STIR_US_SWING : STIR_US_REST - STIR_US_SWING);
	    }

	    /* BOTTOM: chute visits cup 0..5, 1.5 s each */
	    if (now - t_chute >= 1500) {
	        t_chute = now;
	        servo_set(SERVO_CHUTE, cups[c]);
	        char m[24]; int n = snprintf(m, sizeof m, "cup %u\r\n", c);
	        HAL_UART_Transmit(&huart2, (uint8_t *)m, n, 20);
	        c = (c + 1) % 6;
	    }
	#endif

	    /* ---- your sensor test code stays here, switched off ---- */
	#if SENSOR_TEST
		static uint8_t inited = 0, id = 0;
		static uint32_t t_sens = 0;
		char msg[64];
		if (!inited) {
			if (tcs_init(&hi2c1, &id) == HAL_OK) { inited = 1; tcs_led(1); }   /* LED on */
			else HAL_Delay(200);
		} else if (now - t_sens >= 100) {            /* a reading every 0.1 s */
			t_sens = now;
			tcs_rgbc_t v;
			if (tcs_read(&v) == HAL_OK && (at_meas || CAL_FEED) && servo_arrived(SERVO_FEED)) {
				static const uint16_t cup_us[6] = CHUTE_US_INIT;
				color_t col = color_classify(v.c, v.r, v.g, v.b);
				if (col <= COL_BROWN) servo_set(SERVO_CHUTE, cup_us[CUP_OF[col]]);   /* aim the chute at this color's cup */
				int n = snprintf(msg, sizeof msg, "MEAS C=%u R=%u G=%u B=%u -> %s\r\n", v.c, v.r, v.g, v.b, COL_NAME[col]);
				HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 50);
			}
		}
	#endif

	   //the id hold my sensor identification value
	   //inited indicates the sensr has not initialized successfuuly

//	  static uint8_t id = 0, inited = 0; // The uint8_t create me my two variable united and id
//	  char msg[96]; // create me an array of 96 characters called msg this is a temporary storage area where we prepaer message before sending to the computer
//	  // this msg will be storing my "C=1200 R=850 G=210 B=140"
//	  if (!inited) { // from line 118 up 128 will be in charge
//	      HAL_StatusTypeDef st = tcs_init(&hi2c1, &id); // communicate with my sensor "HAL_StatusTypeDef" this must important line this represent the result
//	      // tcs_init() this initalization fucntion from my sensor driver, it will help prepare the sensor and identify
//	      // &hi2c1 the tell the driver to use the STM32's I^2C1 interface which was configured on STM32CubeMX
//	      // &id initial fucntion the can be writtne on
//	      int n = snprintf(msg, sizeof msg, "init status=%d id=0x%02X\r\n", (int)st, id);
//	      // The msg is hwere is the destination character, the sizeof the capacity of the array
//	      // "init status=%d" message format
//	      HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 100);
//	      if (st == HAL_OK) inited = 1;
//	      HAL_Delay(1000);
//	  } else {
//	      tcs_rgbc_t v;
//	      if (tcs_read(&v) == HAL_OK) {
//	          int n = snprintf(msg, sizeof msg, "C=%u R=%u G=%u B=%u\r\n", v.c, v.r, v.g, v.b);
//	          HAL_UART_Transmit(&huart2, (uint8_t *)msg, n, 100);
//	          static uint32_t t0 = 0; static uint8_t led = 1;
//	          if (HAL_GetTick() - t0 > 3000) { t0 = HAL_GetTick(); led ^= 1; tcs_led(led);
//	              HAL_UART_Transmit(&huart2, (uint8_t *)(led ? "LED CMD=1\r\n" : "LED CMD=0\r\n"), 11, 50); }
//	      }
//	      HAL_Delay(300);

//	  }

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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10D19CE4;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 79;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(B1_GPIO_Port, B1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin PA8 */
  GPIO_InitStruct.Pin = LD2_Pin|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
