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
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "ssd1306.h"     // Ajout de la bibliothèque OLED
#include "ssd1306_fonts.h"
#include <stdbool.h>
#include "bmp280.h"
#include <math.h>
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

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
  uint32_t dernier_tick = 0; // Chronometre
  uint32_t test_tick = 0;
  uint8_t etat_leds_simul = 0;   // État On/Off pour le mode simultane
  uint8_t index_led_succ = 0;    // Index de la LED courante pour le mode successif

  uint32_t pulse_width = 1500;   // Démarrage au centre (1500 µs = 1.5ms)

  BMP280_HandleTypedef bmp280; // L'objet qui représente notre capteur
  float temperature, pressure, humidity;

  char mess[100];

  #define ICM_ADDR 0xD2

  uint8_t icm_data[14]; // Tableau pour stocker les 14 octets bruts lus

  // Nos valeurs finales sur 16 bits
  int16_t accel_x, accel_y, accel_z;
  int16_t gyro_x, gyro_y, gyro_z;

  // Nos angles (en floats)
  float roll = 0.0;
  float pitch = 0.0;
  float yaw = 0.0;
  volatile uint8_t icm_data_ready = 0; // Drapeau pour l'interruption ICM
  volatile uint8_t bouton_reset_lacet = 0; // Drapeau pour la réinitialisation du lacet

  FRESULT fres;   // Pour stocker le résultat des fonctions SD
  UINT byteswritten;
  FATFS fs;           // Structure permanente pour la carte SD
  FIL fil;            // Structure permanente pour le fichier
  UINT bw;            // Compteur d'octets écrits
  char buffer_sd[100]; // Tampon texte pour le CSV
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
uint32_t Encoder_Consigne_ARINC(float consigne_pression);
void Envoyer_Trame_ARINC(uint32_t arinc_word);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Fonction pour initialiser le compteur de cycles DWT
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

// La fonction de délai en microsecondes
void DWT_Delay_us(uint32_t us) {
    uint32_t startTick = DWT->CYCCNT;
    // Calcul du nombre de cycles nécessaires : us * (Fréquence CPU en MHz)
    uint32_t delayTicks = us * (SystemCoreClock / 1000000);

    while ((DWT->CYCCNT - startTick) < delayTicks);
}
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
  DWT_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */
  // 1. Init OLED
    ssd1306_Init();
    ssd1306_Fill(Black);
    ssd1306_UpdateScreen();

    // 2. Init BMP280
    bmp280_init_default_params(&bmp280.params);
    bmp280.addr = BMP280_I2C_ADDRESS_0;
    bmp280.i2c = &hi2c1;

    if (!bmp280_init(&bmp280, &bmp280.params)) {
        // Si le capteur n'est pas trouvé, on l'affiche sur l'OLED !
        ssd1306_SetCursor(0, 0);
        ssd1306_WriteString("Erreur BMP280", Font_7x10, White);
        ssd1306_UpdateScreen();
        HAL_Delay(2000);
    } else {
        ssd1306_SetCursor(0, 0);
        ssd1306_WriteString("BMP280 OK !", Font_7x10, White);
        ssd1306_UpdateScreen();
        HAL_Delay(1000);
    }
    // Réveil de l'ICM20948
      uint8_t wake_data = 0x01; // Auto select best clock, disable sleep
      if (HAL_I2C_Mem_Write(&hi2c1, ICM_ADDR, 0x06, 1, &wake_data, 1, 100) == HAL_OK) {
          ssd1306_SetCursor(0, 10);
          ssd1306_WriteString("ICM20948 OK !", Font_7x10, White);
          ssd1306_UpdateScreen();
          // --- ACTIVATION DE L'INTERRUPTION SUR L'ICM20948 ---
          // Écriture de 0x01 dans le registre INT_ENABLE_1 (0x11) pour activer RAW_DATA_RDY_INT
          uint8_t int_en_data = 0x01;
          HAL_I2C_Mem_Write(&hi2c1, ICM_ADDR, 0x11, 1, &int_en_data, 1, 100);
          // --- MODIFICATION DE LA FRÉQUENCE À ~50 HZ ---
	   	// 1. Passage sur la Bank 2 (registre de sélection de banque = 0x7F)
		uint8_t bank2 = 0x20;
		HAL_I2C_Mem_Write(&hi2c1, ICM_ADDR, 0x7F, 1, &bank2, 1, 100);

		// 2. Écriture du diviseur (22 = 0x16) pour le Gyroscope (Registre 0x00)
		uint8_t div_gyro = 0x16;
		HAL_I2C_Mem_Write(&hi2c1, ICM_ADDR, 0x00, 1, &div_gyro, 1, 100);

		// 3. Écriture du diviseur (22 = 0x16) pour l'Accéléromètre (Registre 0x11)
		uint8_t div_accel = 0x16;
		HAL_I2C_Mem_Write(&hi2c1, ICM_ADDR, 0x11, 1, &div_accel, 1, 100);

		// 4. IMPORTANT : Retour sur la Bank 0 pour pouvoir lire les données ensuite !
		uint8_t bank0 = 0x00;
		HAL_I2C_Mem_Write(&hi2c1, ICM_ADDR, 0x7F, 1, &bank0, 1, 100);
         }
      else {
          // Si erreur, essayez avec l'adresse 0xD2
          ssd1306_SetCursor(0, 10);
          ssd1306_WriteString("Erreur ICM", Font_7x10, White);
          ssd1306_UpdateScreen();
      }

      //GPIO REGISTRE
      // 1. Horloges
       RCC->AHB2ENR |= (1 << 0) | (1 << 1);
       // 2. Configuration MODER
       GPIOA->MODER &= ~((3 << 16) | (3 << 22)); // Efface pour PA8 et PA11
       GPIOA->MODER |=  ((1 << 16) | (1 << 22)); // Met en sortie (01)
       GPIOB->MODER &= ~((3 << 0) | (3 << 2));   // Efface pour PB0 et PB1
       GPIOB->MODER |=  ((1 << 0) | (1 << 2));   // Met en sortie (01)
       // Éteindre toutes les LEDs au démarrage
       GPIOA->ODR &= ~((1 << 8) | (1 << 11));
       GPIOB->ODR &= ~((1 << 0) | (1 << 1));


       // Démarrage de la PWM sur le Timer 2, Canal 1
       HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
       // Applique la largeur d'impulsion initiale (1500)
       __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_width);
       // --- TEST DU CHECKPOINT ---
              ssd1306_SetCursor(0, 30);
              ssd1306_WriteString("Pret pour boucle!", Font_7x10, White);
              ssd1306_UpdateScreen();

              HAL_Delay(500); // Laisse la SD s'allumer

              // On tente le montage (mode immédiat = 1 pour forcer la vérification)
              fres = f_mount(&USERFatFS, USERPath, 1);

              if (fres == FR_OK) {
                  ssd1306_SetCursor(0, 40);
                  ssd1306_WriteString("SD Montee !", Font_7x10, White);
                  ssd1306_UpdateScreen();
                  HAL_Delay(2000); // On laisse le temps de lire le succès !
              } else {
                  // Si ça rate, on affiche l'erreur ET ON BLOQUE LE PROGRAMME ICI
                  char err_msg[20];
                  sprintf(err_msg, "Err Mount: %d", fres);
                  ssd1306_SetCursor(0, 40);
                  ssd1306_WriteString(err_msg, Font_7x10, White);
                  ssd1306_UpdateScreen();}
              HAL_Delay(3000);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
	  	  	// --- INTERRUPTION BOUTON : REMISE À ZÉRO DU LACET ---
	        if (bouton_reset_lacet == 1) {
	            bouton_reset_lacet = 0; // On abaisse le drapeau
	            yaw = 0.0;

	            // Optionnel : Un petit indicateur visuel rapide sur l'OLED pour confirmer l'action
	            ssd1306_Fill(Black);
	            ssd1306_SetCursor(0, 20);
	            ssd1306_WriteString("Reset Lacet...", Font_7x10, White);
	            ssd1306_UpdateScreen();
	            HAL_Delay(300); // Court délai pour que l'utilisateur voie la confirmation
	        }

	  	  	// --- TRAITEMENT IMMÉDIAT DE L'ICM VIA INTERRUPTION ---
	        if (icm_data_ready == 1) {
	        	test_tick=HAL_GetTick();
	        	float test_tick_float = (float)test_tick;
	        	float icm_data_ready_float = (float)icm_data_ready;
	        	sprintf(mess, "temps: %.1f | Etat: %.1f\r\n", test_tick_float,icm_data_ready_float);
	        	HAL_UART_Transmit(&huart2, (uint8_t*)mess, strlen(mess), 100);
	            icm_data_ready = 0; // On abaisse le drapeau

	            // Lecture Burst Read des 14 octets
	            HAL_I2C_Mem_Read(&hi2c1, ICM_ADDR, 0x2D, 1, icm_data, 14, 100);

	            // Reconstitution des données
	            accel_x = (int16_t)((icm_data[0] << 8) | icm_data[1]);
	            accel_y = (int16_t)((icm_data[2] << 8) | icm_data[3]);
	            accel_z = (int16_t)((icm_data[4] << 8) | icm_data[5]);
	            gyro_z  = (int16_t)((icm_data[10] << 8) | icm_data[11]);

	            // Calculs mathématiques des angles
	            float ax = accel_x / 16384.0;
	            float ay = accel_y / 16384.0;
	            float az = accel_z / 16384.0;
	            float gz = gyro_z / 131.0;

	            roll = atan2(ay, az) * (180.0 / 3.14159);
	            pitch = atan2(-ax, sqrt(ay*ay + az*az)) * (180.0 / 3.14159);

	            // L'intégration du lacet devient ultra-précise car déclenchée par le matériel
	            yaw = yaw + (gz * 0.02); // Adapter le delta t à la fréquence de l'ICM (ex: 0.02s pour 50Hz)
	            yaw = yaw + 0.00473;

	            // Mise à jour immédiate de l'actionneur (Servo) pour une réactivité maximale
	            int32_t pulse = 1500 + (int32_t)(yaw * 5.0);
	            if (pulse > 2300) pulse = 2300;
	            if (pulse < 700) pulse = 700;
	            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);

	            // Gestion des alarmes LEDs par registres (Réactivité instantanée)
	            if (roll > 40.0) GPIOB->ODR |= (1 << 0); else GPIOB->ODR &= ~(1 << 0);
	            if (roll < -40.0) GPIOB->ODR |= (1 << 1); else GPIOB->ODR &= ~(1 << 1);
	            // Alarme Tangage Haut (> 40°) sur D9 (PA8)
	           	if (pitch > 40.0) GPIOA->ODR |= (1 << 8); else GPIOA->ODR &= ~(1 << 8);
	           	// Alarme Tangage Bas (< -40°) sur D10 (PA11)
	            if (pitch < -40.0) GPIOA->ODR |= (1 << 11);	else GPIOA->ODR &= ~(1 << 11);

	        }





	  // 3. ACQUISITION ET AFFICHAGE BMP280 (Séquenceur Non-bloquant à 5 Hz)
	        if ((HAL_GetTick() - dernier_tick) >= 200) {

	            dernier_tick = HAL_GetTick(); // On réinitialise le chronomètre

	            // On demande au capteur de faire une mesure
	            bool bme_status = bmp280_read_float(&bmp280, &temperature, &pressure, &humidity);

	            // On efface l'écran
	            ssd1306_Fill(Black);

	            if (bme_status) {
	                // Affichage de la Température
	                sprintf(mess, "Temperature: %.2f C", temperature);
	                ssd1306_SetCursor(0, 0);
	                ssd1306_WriteString(mess, Font_6x8, White);

	                // Affichage de la Pression (en hPa)
	                sprintf(mess, "Pression: %.2f hPa", pressure / 100.0);
	                ssd1306_SetCursor(0, 10);
	                ssd1306_WriteString(mess, Font_6x8, White);
	            }

	            //Arinc
	            // On prépare le mot ARINC
	            uint32_t trame_arinc = Encoder_Consigne_ARINC(pressure / 100.0);
	            // On l'envoie physiquement
	            Envoyer_Trame_ARINC(trame_arinc);

				  // 5. AFFICHAGE (Terminal et OLED)
				  // Sur le terminal :
	              sprintf(mess, "T: %.1f C | P: %.1f hPa | R: %.1f | T: %.1f | L: %.1f\r\n", temperature, (pressure / 100.0), roll, pitch, yaw);
				  HAL_UART_Transmit(&huart2, (uint8_t*)mess, strlen(mess), 100);

				  sprintf(mess, "Roulis: %.0f", roll);
				  ssd1306_SetCursor(0, 20);
				  ssd1306_WriteString(mess, Font_6x8, White);

				  sprintf(mess, "Tangage : %.0f", pitch);
				  ssd1306_SetCursor(0, 30);
				  ssd1306_WriteString(mess, Font_6x8, White);

				  sprintf(mess, "Lacet: %.0f", yaw);
				  ssd1306_SetCursor(0, 40);
				  ssd1306_WriteString(mess, Font_6x8, White);

				  ssd1306_UpdateScreen();

	        }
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_I2C1
                              |RCC_PERIPHCLK_ADC;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;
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
  hi2c1.Init.Timing = 0x00300F38;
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  HAL_GPIO_WritePin(GPIOA, ARINC_LSB_Pin|ARINC_MSB_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARINC_LSB_Pin ARINC_MSB_Pin */
  GPIO_InitStruct.Pin = ARINC_LSB_Pin|ARINC_MSB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI1_CS_Pin */
  GPIO_InitStruct.Pin = SPI1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI1_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

}

/* USER CODE BEGIN 4 */
// Fonction pour encoder la consigne de pression (Label 256, SDI=0, SSM=0)
  uint32_t Encoder_Consigne_ARINC(float consigne_pression) {
      uint32_t arinc_word = 0;

      // 1. Label : 256 en octal (Le '0' devant est OBLIGATOIRE en C)
      uint8_t label = 0256;

      // 2. SDI : Forcé à 0
      uint8_t sdi = 0b00;

      // 3. Données : On s'assure qu'elle ne dépasse pas 19 bits (Masque 0x7FFFF)
      // On multiplie par 10 pour garder une décimale (ex: 1013.2 hPa -> 10132)
      uint32_t data = (uint32_t)(consigne_pression * 10.0);
      // On s'assure que la donnée ne dépasse pas 19 bits avec un masque (0x7FFFF)
      data = data & 0x7FFFF;

      // 4. SSM : Forcé à 0
      uint8_t ssm = 0b00;

      // --- ASSEMBLAGE DU MOT ---
      arinc_word |= label;               // Place le label (Bits 1-8)
      arinc_word |= (sdi << 8);          // Place le SDI (Bits 9-10)
      arinc_word |= (data << 10);        // Place les données (Bits 11-29)
      arinc_word |= (ssm << 29);         // Place le SSM (Bits 30-31)

      // 5. Calcul de la Parité Impaire (Bit 32)
      uint32_t nombre_de_un = 0;
      for (int i = 0; i < 31; i++) {
          if ((arinc_word >> i) & 1) {
              nombre_de_un++;
          }
      }

      // Si pair, on ajoute un '1' pour rendre le total impair
      if (nombre_de_un % 2 == 0) {
          arinc_word |= (1 << 31);
      }

      return arinc_word;
  }



  void Envoyer_Trame_ARINC(uint32_t arinc_word) { // arinc_word est le uint32_t calculé par la fonction Encoder_ARINC_Pression()
      // 1. On COUPE toutes les interruptions (SysTick ne viendra plus nous embêter)
      __disable_irq();

      // 2. On boucle sur les 32 bits (du bit 1 au bit 32)
      // En ARINC, le bit 1 (Label) part en premier !
      for (int i = 0; i < 32; i++) {

          // On extrait le bit courant (0 ou 1)
          uint8_t bit_valeur = (arinc_word >> i) & 0x01;

          // --- PREMIÈRE MOITIÉ DU BIT ---
          if (bit_valeur == 1) {
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_SET);   // A=1 (+5V)
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET); // B=0
          } else {
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_RESET); // A=0 (-5V)
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);   // B=1
          }

          DWT_Delay_us(50); // Ce délai sera maintenant mathématiquement parfait

          // --- DEUXIÈME MOITIÉ DU BIT (Retour à Zéro) ---
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_RESET); // A=0 (GND)
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET); // B=0

          DWT_Delay_us(50);
      }
      // 3. On attend un petit peu (temps de silence obligatoire entre deux trames ARINC)
      // En basse vitesse, c'est minimum 4 bits de repos (soit 400 us)
      DWT_Delay_us(400);
      // 4. On RÉACTIVE les interruptions (Le système reprend sa vie normale)
      __enable_irq();
  }

  void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
  {
      // Si l'interruption vient bien de la broche PA0
      if (GPIO_Pin == GPIO_PIN_1)
      {
          icm_data_ready = 1; // On lève le drapeau pour le while(1)
      }
      // Si l'interruption vient du bouton de reset sur PA3
      else if (GPIO_Pin == GPIO_PIN_3){

      static uint32_t dernier_appui = 0;

      uint32_t temps_actuel = HAL_GetTick(); // On regarde l'heure actuelle en ms

      // ANTI-REBOND : Si plus de 200 ms se sont écoulées depuis le dernier appui validé
      if ((temps_actuel - dernier_appui) > 200)
      {
    	  bouton_reset_lacet = 1;       // On lève le drapeau pour le while(1)
    	  dernier_appui = temps_actuel; // On met à jour l'heure du dernier appui
      }
      }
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
