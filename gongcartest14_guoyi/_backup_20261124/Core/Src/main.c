/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "uart.h"
#include "servo.h"
#include "oled.h"
#include "hwt101.h"
#include "motor.h"
#include "callback.h"
#include "mode.h"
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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void System_IwdgStart(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int target_speed_1;
int target_speed_2;

int32_t start_Encoder_L = 0;
int32_t start_Encoder_R = 0;

volatile int my_target_dist;
volatile float my_target_angle;
volatile uint8_t auto_sequence_active;//自动跑开始标志

/* ???????? */
int direction = direction_left;
int safe = safe_up;

/* ????????? */
float mode1 = 0.0f;
float mode2 = 0.0f;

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
  MX_TIM10_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_TIM11_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM9_Init();
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  Servo_Init();
  Servo_Home();          /* safe power-on posture so the arm cannot fall */

  if (HWT101_Init(&huart2) != HAL_OK) {
      Error_Handler();
  }

  {
      uint32_t yaw_zero_start = HAL_GetTick();
      while (!HWT101_ZeroYaw()) {
          if ((uint32_t)(HAL_GetTick() - yaw_zero_start) >= 2000U) {
              Error_Handler();
          }
      }
  }

  Motor_Init();
  Key_Init();

  upper_control_enabled = 0U;
  auto_sequence_active = 0U;
  auto_imu_fault_latched = 0U;
  app_stage = APP_WAIT_START;

  UART_Init();

  if (HAL_TIM_Base_Start_IT(&htim9) != HAL_OK) {
      Error_Handler();
  }

  {
      uint32_t select_start = HAL_GetTick();
      KeyEvent key_event;

      /* 3秒内按 R_LEFT/R_RIGHT 选择左下/右下起点；默认左下角。 */
      while ((uint32_t)(HAL_GetTick() - select_start) < 3000U) {
          Key_Scan();
          while (Key_GetEvent(&key_event)) {
              if (key_event.type == KEY_EVENT_PRESSED) {
                  mode_direction_select(&key_event);
              }
          }
          HAL_Delay(1);
      }
  }

  if (!Control_StartMission(direction)) {
      Error_Handler();
  }
  System_IwdgStart();    /* 200 ms watchdog, armed only after the boot sequence */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    static uint32_t last_telem_tick = 0U;
    uint32_t now;

    // ??????λ??????????????
    Control_Task();
    UART_HealthCheck();
    IWDG->KR = 0xAAAAU;    /* feed the watchdog */

    // ???????????????50ms ??Σ?
    now = HAL_GetTick();
    if ((uint32_t)(now - last_telem_tick) >= 50U) {
        last_telem_tick = now;
        Control_SendTelemetry();
    }

    HAL_Delay(1);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* Independent watchdog: LSI ~32 kHz / 32 = 1 ms per tick, 200 ms timeout.
 *
 * NOTE: the IWDG shadow registers are updated on the LSI clock.  If the LSI
 * is not running yet, PVU/RVU never clear and waiting on IWDG->SR hangs the
 * boot forever (the 100 Hz interrupt keeps driving the car, the state machine
 * does not).  Enable the LSI first and bound every wait. */
static void System_IwdgStart(void)
{
  uint32_t guard;

  __HAL_RCC_LSI_ENABLE();
  guard = 0U;
  while (__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY) == RESET) {
      if (++guard > 200000U) break;   /* LSI is normally ready in ~40 us */
  }

  IWDG->KR  = 0x5555U;   /* unlock PR/RLR */
  IWDG->PR  = 3U;        /* /32 */
  IWDG->RLR = 200U;      /* 200 ms */

  guard = 0U;
  while (IWDG->SR != 0U) {
      if (++guard > 200000U) break;   /* never block the boot here */
  }

  IWDG->KR  = 0xAAAAU;   /* reload */
  IWDG->KR  = 0xCCCCU;   /* start */

  /* Freeze the IWDG while the core is halted in the debugger, otherwise a
   * breakpoint lets it reset the MCU. */
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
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
  Motor_EmergencyStop();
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
