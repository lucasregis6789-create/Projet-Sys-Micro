// -- SCANNER I2C --
	sprintf(mess, "Demarrage du scan I2C...\r\n");
	HAL_UART_Transmit(&huart2, (uint8_t*)mess, strlen(mess), 100);
	for(uint8_t i = 1; i < 128; i++) {
		// On teste chaque adresse une par une
		HAL_StatusTypeDef result = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(i<<1), 2, 2);
		if (result == HAL_OK) {
			sprintf(mess, "Composant I2C trouve a l'adresse : 0x%X\r\n", i);
			HAL_UART_Transmit(&huart2, (uint8_t*)mess, strlen(mess), 100);
		}
	}
	sprintf(mess, "Scan termine.\r\n");
	HAL_UART_Transmit(&huart2, (uint8_t*)mess, strlen(mess), 100);

