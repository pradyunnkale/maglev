/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - PID Levitation Control (Ultrasonic)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h> // Required for printf

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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

COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;

TIM_HandleTypeDef htim2;  // PWM output
TIM_HandleTypeDef htim3;  // Echo timing for ultrasonic sensor

/* USER CODE BEGIN PV */

// --- PID TUNING PARAMETERS ---
// Start with small values and increase Kp until it oscillates, then add Kd.
float Kp = 50.0f;   
float Ki = 2.0f;    
float Kd = 1.5f;   

float V_supply = 12.0f;
float setpoint = 0.10f; // Target position in meters (10cm)

// --- PID STATE VARIABLES ---
float error = 0.0f;
float prev_error = 0.0f;
float integral = 0.0f;
float derivative = 0.0f;
float pid_output = 0.0f;

// --- ULTRASONIC SENSOR DATA ---
volatile uint32_t echo_start = 0;
volatile uint32_t echo_end = 0;
volatile uint8_t echo_captured = 0;

float current_distance = 0.0f;  // in meters

// --- OUTPUT ---
float duty_cycle = 0.0f;

// --- TIMING VARIABLES ---
uint32_t last_pid_tick = 0;
uint32_t last_print_tick = 0;
uint32_t last_trigger_tick = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
void Ultrasonic_Trigger(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin);
float Ultrasonic_Read(volatile uint32_t* start, volatile uint32_t* end, volatile uint8_t* captured);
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  
  /* USER CODE BEGIN 2 */
  
  // 1. Start PWM on Timer 2 Channel 1 for motor control
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  
  // 2. Start Input Capture timer for ultrasonic echo measurement
  HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);  // Ultrasonic sensor echo

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_BLUE);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button */
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN BSP */
  printf("STM32 Levitation Controller Started.\r\n");
  BSP_LED_On(LED_GREEN);
  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  
  last_pid_tick = HAL_GetTick();
  last_trigger_tick = HAL_GetTick();

  while (1)
  {
    uint32_t current_tick = HAL_GetTick();

    // ============================================================
    // TASK 0: TRIGGER ULTRASONIC SENSOR (Every 60ms minimum)
    // ============================================================
    if ((current_tick - last_trigger_tick) >= 60)
    {
        last_trigger_tick = current_tick;
        
        // Trigger ultrasonic sensor on PA6
        Ultrasonic_Trigger(GPIOA, GPIO_PIN_6);
    }

    // ============================================================
    // TASK 1: HIGH SPEED CONTROL LOOP (Runs roughly every 10ms)
    // ============================================================
    if ((current_tick - last_pid_tick) >= 10) 
    {
        // 1. Calculate exactly how much time passed (in seconds)
        float dt = (float)(current_tick - last_pid_tick) / 1000.0f;
        last_pid_tick = current_tick; // Update timestamp

        // 2. Read ultrasonic distance
        current_distance = Ultrasonic_Read(&echo_start, &echo_end, &echo_captured);

        // 3. Current position is the measured distance

        // 4. Calculate Error
        error = setpoint - current_distance;

        // 5. PID Calculation
        
        // Proportional
        float P_term = Kp * error;

        // Integral (with Anti-Windup)
        // Only increase integral if output isn't saturated
        if (duty_cycle > 0.01f && duty_cycle < 0.99f) {
            integral += error * dt;
        }
        float I_term = Ki * integral;

        // Derivative
        if (dt > 0.0f) {
            derivative = (error - prev_error) / dt;
        }
        float D_term = Kd * derivative;

        // Sum
        pid_output = P_term + I_term + D_term;

        // 6. Convert Voltage to Duty Cycle
        duty_cycle = pid_output / V_supply;

        // 7. Hard Clamping (Safety)
        if (duty_cycle < 0.0f) duty_cycle = 0.0f;
        if (duty_cycle > 1.0f) duty_cycle = 1.0f;

        // 8. Write to Hardware (PWM)
        // Get the Period (AutoReload Register) to scale correctly
        uint32_t arr_value = __HAL_TIM_GET_AUTORELOAD(&htim2);
        uint32_t ccr_value = (uint32_t)(duty_cycle * (float)arr_value);
        
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ccr_value);

        // Save error for next loop
        prev_error = error;
    }

    // ============================================================
    // TASK 2: TELEMETRY LOOP (Runs every 100ms to save CPU)
    // ============================================================
    if ((current_tick - last_print_tick) >= 100)
    {
        last_print_tick = current_tick;
        
        // Convert floats to integer milli-units for printing
        // Example: 0.100 becomes 100 (mm)
        int dist_mm = (int)(current_distance * 1000); 
        int duty_percent = (int)(duty_cycle * 100);
        int setpoint_mm = (int)(setpoint * 1000);

        // Print integers. Safe for all STM32 compilers.
        printf("Distance:%dmm Setpoint:%dmm DC:%d%%\n\r", 
                dist_mm, setpoint_mm, duty_percent);
        
        BSP_LED_Toggle(LED_BLUE); // Heartbeat LED
    }

    // Handle Button
    if (BspButtonState == BUTTON_PRESSED)
    {
      BspButtonState = BUTTON_RELEASED;
      BSP_LED_Toggle(LED_GREEN);
    }
    
  }
  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Macro to configure the PLL clock source
  */
  __HAL_RCC_PLL_PLLSOURCE_CONFIG(RCC_PLLSOURCE_HSI);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  // No additional peripheral clock config needed for GPIO and basic timers
}

/**
  * @brief TIM3 Initialization Function (Ultrasonic Echo)
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
  TIM_IC_InitTypeDef sConfigIC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 64 - 1;  // For 64MHz -> 1MHz (1us resolution)
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  HAL_TIM_MspPostInit(&htim2);
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  
  // Configure trigger pin as output
  // PA6 = Ultrasonic sensor trigger
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  
  // Echo pin (PA8) configured automatically by HAL_TIM_IC_MspInit for TIM3_CH1
}

/* USER CODE BEGIN 4 */

/**
  * @brief Trigger ultrasonic sensor with 10us pulse
  * @param GPIOx: GPIO port
  * @param GPIO_Pin: GPIO pin
  * @retval None
  */
void Ultrasonic_Trigger(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_SET);
  // 10us delay using cycle-accurate delay
  for(volatile int i = 0; i < 64; i++); // ~10us at 64MHz
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_RESET);
}

/**
  * @brief Read distance from ultrasonic sensor
  * @param start: pointer to echo start time
  * @param end: pointer to echo end time
  * @param captured: pointer to capture flag
  * @retval Distance in meters
  */
float Ultrasonic_Read(volatile uint32_t* start, volatile uint32_t* end, volatile uint8_t* captured)
{
  if (*captured)
  {
    *captured = 0;
    uint32_t pulse_width = *end - *start;  // in microseconds
    
    // Distance = (time * speed_of_sound) / 2
    // Speed of sound = 343 m/s = 0.0343 cm/us
    // Distance (m) = pulse_width (us) * 0.000343 / 2
    float distance = (float)pulse_width * 0.0001715f;
    
    // Clamp to reasonable range (2cm to 400cm)
    if (distance < 0.02f) distance = 0.02f;
    if (distance > 4.0f) distance = 4.0f;
    
    return distance;
  }
  return 0.1f;  // Default value if no echo received
}

/**
  * @brief Input capture callback for TIM3 (Ultrasonic sensor)
  * @param htim: Timer handle
  * @retval None
  */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_SET)  // Rising edge
    {
      echo_start = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    }
    else  // Falling edge
    {
      echo_end = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      echo_captured = 1;
    }
  }
}

/* USER CODE END 4 */

/**
  * @brief BSP Push Button callback
  * @param Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    BspButtonState = BUTTON_PRESSED;
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */