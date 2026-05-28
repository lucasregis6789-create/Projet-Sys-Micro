/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart2;
/* USER CODE BEGIN PV */
 uint8_t mode = 0;
 uint8_t frequence = 1;         // 1, 2 ou 4 Hz
 uint32_t delai_ms = 500;       // Delai de basculement (500ms pour 1Hz)
 uint32_t dernier_tick_led = 0; // Chronometre pour les LEDs
 uint8_t etat_leds_simul = 0;   // État On/Off pour le mode simultane
 uint8_t index_led_succ = 0;    // Index de la LED courante pour le mode successif
 // Memorisation de l'etat precedent des boutons (pour détecter le front montant)
 uint8_t last_btn1 = GPIO_PIN_SET;
 uint8_t last_btn2 = GPIO_PIN_SET;
 uint32_t pulse_width = 1500;   // Démarrage au centre (1500 µs = 1.5ms)
 uint32_t adc_raw = 0;       // Valeur brute lue par l'ADC (0 à 4095)
 float voltage = 0.0;        // Tension calculée en Volts
 float temperature = 0.0;    // Température finale en °C
 char mess[100];
/* USER CODE END PV */
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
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
 MX_USART2_UART_Init();
 MX_TIM2_Init();
 MX_ADC1_Init();
 /* USER CODE BEGIN 2 */
 // Démarrage de la PWM sur le Timer 2, Canal 1
   HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
   // Applique la largeur d'impulsion initiale (1500)
   __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_width);
 /* USER CODE END 2 */
 /* Infinite loop */
 /* USER CODE BEGIN WHILE */
 while (1)
 {
	  // 1. LECTURE DES BOUTONS
	  uint8_t btn1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1); // A1
	  uint8_t btn2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3); // A2
	  // -- Gestion du Bouton 1 (Mode d'affichage) --
	  if (btn1 == GPIO_PIN_RESET && last_btn1 == GPIO_PIN_SET) {
		  mode = !mode; // Bascule entre 0 et 1
		  if (mode == 0) {
			  sprintf(mess, "simultane\n\r");
		  } else {
			  sprintf(mess, "successif\n\r");
		  }
		  HAL_UART_Transmit(&huart2, (uint8_t*)mess, (int)strlen(mess), 100);
		  // Réinitialisation de l'affichage lors du changement
		  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
		  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_11, GPIO_PIN_RESET);
		  etat_leds_simul = 0;
		  index_led_succ = 0;
		  //Gestion PWM servomoteur
		  pulse_width += 50;
		  // Limite de sécurité (ne pas dépasser ~2300µs pour ne pas casser le servo)
		  if (pulse_width > 2300) pulse_width = 2300;
		  // Mise à jour du signal PWM
		  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_width);
		  // Affichage sur le terminal série
		  sprintf(mess, "Pulse: %lu us\n\r", pulse_width);
		  HAL_UART_Transmit(&huart2, (uint8_t*)mess, (int)strlen(mess), 100);
		  HAL_Delay(50); // Petit délai anti-rebond (debounce)
	  }
	  last_btn1 = btn1;
	  // -- Gestion du Bouton 2 (Fréquence) --
	  if (btn2 == GPIO_PIN_RESET && last_btn2 == GPIO_PIN_SET) {
		  if (frequence == 1) {
			  frequence = 2;
			  delai_ms = 250;
		  } else if (frequence == 2) {
			  frequence = 4;
			  delai_ms = 125;
		  } else if (frequence == 4) {
			  frequence = 1;
			  delai_ms = 500;
		  }
		  sprintf(mess, "Frequence: %d Hz\n\r", frequence);
		  HAL_UART_Transmit(&huart2, (uint8_t*)mess, (int)strlen(mess), 100);
		  //Gestion PWM servomoteur
		  pulse_width -= 50; // On retire 50 µs
		  // Limite de sécurité (ne pas descendre sous ~700µs)
		  if (pulse_width < 700) pulse_width = 700;
		  // Mise à jour du signal PWM
		  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_width);
		  // Affichage sur le terminal série
		  sprintf(mess, "Pulse: %lu us\n\r", pulse_width);
		  HAL_UART_Transmit(&huart2, (uint8_t*)mess, (int)strlen(mess), 100);
		  HAL_Delay(50); // Petit délai anti-rebond (debounce)
	  }
	  last_btn2 = btn2;
	  // 2. GESTION DU CLIGNOTEMENT (Sans bloquer le processeur)
	  if ((HAL_GetTick() - dernier_tick_led) >= delai_ms) {
		  dernier_tick_led = HAL_GetTick(); // On réinitialise le chronomètre
		  if (mode == 0) {
			  // MODE SIMULTANÉ : On inverse l'état de toutes les LEDs en même temps
			  etat_leds_simul = !etat_leds_simul;
			  GPIO_PinState state = etat_leds_simul ? GPIO_PIN_SET : GPIO_PIN_RESET;
			  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, state); // D3
			  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, state); // D6
			  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, state); // D9
			  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, state); // D10
		  } else {
			  // MODE SUCCESSIF : Chenillard classique
			  // On éteint d'abord toutes les LEDs
			  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
			  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_11, GPIO_PIN_RESET);
			  // On allume uniquement la LED ciblée par l'index
			  if (index_led_succ == 0) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
			  else if (index_led_succ == 1) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
			  else if (index_led_succ == 2) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
			  else if (index_led_succ == 3) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
			  // On passe à la LED suivante (boucle de 0 à 3)
			  index_led_succ++;
			  if (index_led_succ > 3) {
				  index_led_succ = 0;
			  }
		  }
	  }
	  /* ---------------------------------------------------
	   3. ACQUISITION DE LA TEMPÉRATURE (Polling Mode)
	   --------------------------------------------------- */
	  // 1. Ordre de démarrage de la conversion ADC
	  HAL_ADC_Start(&hadc1);
	  // 2. On attend que la conversion soit terminée (Timeout de 10 millisecondes)
	  if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
		  // 3. Récupération de la valeur numérique brute
		  adc_raw = HAL_ADC_GetValue(&hadc1);
		  // 4. Calculs mathématiques
	      voltage = ((float)adc_raw / 4095.0) * 3.3; // Conversion Numérique -> Tension
		  temperature = voltage / 0.01;              // Conversion Tension -> Température
		  // 5. Affichage (%.2f permet d'afficher 2 chiffres après la virgule)
		  sprintf(mess, "Val brute: %lu | V: %.2f | Temp: %.2f C\r\n", adc_raw, voltage, temperature);
		  HAL_UART_Transmit(&huart2, (uint8_t*)mess, (int)strlen(mess), 100);
	  }
	  HAL_ADC_Stop(&hadc1);// 6. Arrêt de l'ADC jusqu'au prochain tour de boucle
	  HAL_Delay(10); // Laisse respirer le CPU lors de la scrutation infinie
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
 RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
 /** Configure LSE Drive Capability
 */
 HAL_PWR_EnableBkUpAccess();
 __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);
 /** Initializes the RCC Oscillators according to the specified parameters
 * in the RCC_OscInitTypeDef structure.
 */
 RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
 RCC_OscInitStruct.LSEState = RCC_LSE_ON;
 RCC_OscInitStruct.MSIState = RCC_MSI_ON;
 RCC_OscInitStruct.MSICalibrationValue = 0;
 RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
 RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
 RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
 RCC_OscInitStruct.PLL.PLLM = 1;
 RCC_OscInitStruct.PLL.PLLN = 16;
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
 if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
 {
   Error_Handler();
 }
 PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_ADC;
 PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
 PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_PLLSAI1;
 PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
 PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
 PeriphClkInit.PLLSAI1.PLLSAI1N = 16;
 PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV7;
 PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV2;
 PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV2;
 PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_ADC1CLK;
 if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
 {
   Error_Handler();
 }
 /** Configure the main internal regulator output voltage
 */
 if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
 {
   Error_Handler();
 }
 /** Enable MSI Auto calibration
 */
 HAL_RCCEx_EnableMSIPLLMode();
}
/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void)
{
 /* USER CODE BEGIN ADC1_Init 0 */
 /* USER CODE END ADC1_Init 0 */
 ADC_ChannelConfTypeDef sConfig = {0};
 /* USER CODE BEGIN ADC1_Init 1 */
 /* USER CODE END ADC1_Init 1 */
 /** Common config
 */
 hadc1.Instance = ADC1;
 hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
 hadc1.Init.Resolution = ADC_RESOLUTION_12B;
 hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
 hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
 hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
 hadc1.Init.LowPowerAutoWait = DISABLE;
 hadc1.Init.ContinuousConvMode = DISABLE;
 hadc1.Init.NbrOfConversion = 1;
 hadc1.Init.DiscontinuousConvMode = DISABLE;
 hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
 hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
 hadc1.Init.DMAContinuousRequests = DISABLE;
 hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
 hadc1.Init.OversamplingMode = DISABLE;
 if (HAL_ADC_Init(&hadc1) != HAL_OK)
 {
   Error_Handler();
 }
 /** Configure Regular Channel
 */
 sConfig.Channel = ADC_CHANNEL_9;
 sConfig.Rank = ADC_REGULAR_RANK_1;
 sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
 sConfig.SingleDiff = ADC_SINGLE_ENDED;
 sConfig.OffsetNumber = ADC_OFFSET_NONE;
 sConfig.Offset = 0;
 if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
 {
   Error_Handler();
 }
 /* USER CODE BEGIN ADC1_Init 2 */
 /* USER CODE END ADC1_Init 2 */
}
/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void)
{
 /* USER CODE BEGIN TIM2_Init 0 */
 /* USER CODE END TIM2_Init 0 */
 TIM_ClockConfigTypeDef sClockSourceConfig = {0};
 TIM_MasterConfigTypeDef sMasterConfig = {0};
 TIM_OC_InitTypeDef sConfigOC = {0};
 /* USER CODE BEGIN TIM2_Init 1 */
 /* USER CODE END TIM2_Init 1 */
 htim2.Instance = TIM2;
 htim2.Init.Prescaler = 31;
 htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
 htim2.Init.Period = 19999;
 htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
 htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
 if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
 {
   Error_Handler();
 }
 sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
 if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
 {
   Error_Handler();
 }
 if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
 {
   Error_Handler();
 }
 sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
 sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
 if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
 {
   Error_Handler();
 }
 sConfigOC.OCMode = TIM_OCMODE_PWM1;
 sConfigOC.Pulse = 0;
 sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
 sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
 if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
 {
   Error_Handler();
 }
 /* USER CODE BEGIN TIM2_Init 2 */
 /* USER CODE END TIM2_Init 2 */
 HAL_TIM_MspPostInit(&htim2);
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
 /* GPIO Ports Clock Enable */
 __HAL_RCC_GPIOC_CLK_ENABLE();
 __HAL_RCC_GPIOA_CLK_ENABLE();
 __HAL_RCC_GPIOB_CLK_ENABLE();
 /*Configure GPIO pin Output Level */
 HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|LD3_Pin, GPIO_PIN_RESET);
 /*Configure GPIO pin Output Level */
 HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_11, GPIO_PIN_RESET);
 /*Configure GPIO pins : PA1 PA3 */
 GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_3;
 GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
 GPIO_InitStruct.Pull = GPIO_PULLUP;
 HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
 /*Configure GPIO pins : PB0 PB1 LD3_Pin */
 GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|LD3_Pin;
 GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
 GPIO_InitStruct.Pull = GPIO_NOPULL;
 GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
 HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
 /*Configure GPIO pins : PA8 PA11 */
 GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_11;
 GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
 GPIO_InitStruct.Pull = GPIO_NOPULL;
 GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
 HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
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
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

