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
#include "can.h"
#include "dma.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_common.h"
#include <stdbool.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint8_t r, g, b;
} rgb_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// LED STRIP (WS2815, 1.25 us bit @ 80 MHz timer clock, TIM1 ARR = 99)
#define LED_COUNT 300u
#define LED_T0H 28u          // 350 ns
#define LED_T1H 70u          // 875 ns
#define LED_RESET_SLOTS 300u // ~375 us low > 280 us reset
#define LED_BUF_LEN (LED_COUNT * 24u + LED_RESET_SLOTS)
#define LED_REFRESH_MS 500u // resend periodically in case the strip glitches

// COLORS
#define COLOR_RED ((rgb_t){255, 0, 0})
#define COLOR_ORANGE ((rgb_t){255, 80, 0})
#define COLOR_PURPLE ((rgb_t){128, 0, 128})
#define COLOR_GREEN ((rgb_t){0, 255, 0})
#define COLOR_BLUE ((rgb_t){0, 0, 255})
#define COLOR_DIM_WHITE ((rgb_t){40, 40, 40})

// STATE -> COLOR
#define COLOR_SOFT_ESTOP COLOR_RED
#define COLOR_MANUAL COLOR_GREEN
#define COLOR_AUTONOMOUS COLOR_BLUE
#define COLOR_STATIONKEEPING COLOR_PURPLE

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// STATE
static boat_state_t boat_state;

// TIMEOUT
static uint32_t last_state_rx_ms = 0;
static bool state_valid = false;

// CAN
static uint32_t can_rx_bad = 0;

// LED
static uint16_t led_buf[LED_BUF_LEN]; // CCR values, tail stays 0 for reset
static volatile bool led_busy = false;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void failsafe(void);

static void init_can(void);
static void poll_can_rx(void);

static bool led_set_color(rgb_t c);
static rgb_t led_color_for_state(boat_state_t s);
static void led_update(boat_state_t s);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void failsafe(void) { boat_state = SOFT_ESTOP; }

static void init_can(void) {
  CAN_FilterTypeDef f = {0};

  f.FilterBank = 0;
  f.FilterMode = CAN_FILTERMODE_IDMASK;
  f.FilterScale = CAN_FILTERSCALE_32BIT;
  f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  f.FilterActivation = CAN_FILTER_ENABLE;
  f.SlaveStartFilterBank = 14;

  f.FilterIdHigh = (CAN_ID_BOAT_STATE << 5);
  f.FilterIdLow = 0x0000;            // IDE = 0, RTR = 0
  f.FilterMaskIdHigh = (0x7FF << 5); // mask -> need all 11 bits to match
  f.FilterMaskIdLow = 0x0006;        // IDE and RTR must match (std data only)

  if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) {
    Error_Handler();
  }

  // init comms
  if (HAL_CAN_Start(&hcan1) != HAL_OK) {
    Error_Handler();
  }
}

static void poll_can_rx(void) {
  CAN_RxHeaderTypeDef hdr;
  uint8_t payload[8];

  // iter through CAN RX FIFO
  while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &hdr, payload) != HAL_OK)
      break;

    // filter already limits, but double-check
    if (hdr.IDE != CAN_ID_STD || hdr.RTR != CAN_RTR_DATA ||
        hdr.StdId != CAN_ID_BOAT_STATE)
      continue;

    if (hdr.DLC != sizeof(boat_state_msg_t)) {
      can_rx_bad++;
      continue;
    }

    boat_state_msg_t msg;
    memcpy(&msg, payload, sizeof(msg));

    switch (msg.state) {
    case SOFT_ESTOP:
    case MANUAL:
    case AUTONOMOUS:
    case STATIONKEEPING:
      boat_state = (boat_state_t)msg.state;
      last_state_rx_ms = HAL_GetTick();
      state_valid = true;
      break;
    default:
      // unknown state -> ignore
      can_rx_bad++;
      break;
    }
  }
}

// fills whole strip w/ one color
static bool led_set_color(rgb_t c) {
  // previous transfer still using led_buf
  if (led_busy)
    return false;

  // WS2815 wants GRB, MSB first
  uint32_t grb = ((uint32_t)c.g << 16) | ((uint32_t)c.r << 8) | c.b;

  uint16_t *p = led_buf;
  for (uint32_t i = 0; i < LED_COUNT; i++) {
    for (int bit = 23; bit >= 0; bit--) {
      *p++ = ((grb >> bit) & 1u) ? LED_T1H : LED_T0H;
    }
  }
  // rest of buf already 0 -> line low (reset)

  led_busy = true;
  if (HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, (uint32_t *)led_buf,
                            LED_BUF_LEN) != HAL_OK) {
    led_busy = false;
    return false;
  }
  return true;
}

static rgb_t led_color_for_state(boat_state_t s) {
  switch (s) {
  case SOFT_ESTOP:
    return COLOR_SOFT_ESTOP;
  case MANUAL:
    return COLOR_MANUAL;
  case AUTONOMOUS:
    return COLOR_AUTONOMOUS;
  case STATIONKEEPING:
    return COLOR_STATIONKEEPING;
  default:
    return COLOR_DIM_WHITE;
  }
}

// color sent on change & periodically
static void led_update(boat_state_t s) {
  static uint8_t prev_state = 0; // 0 = invalid -> forces first send
  static uint32_t last_led_ms = 0;

  uint32_t now = HAL_GetTick();

  if (s != prev_state || now - last_led_ms >= LED_REFRESH_MS) {
    if (led_set_color(led_color_for_state(s))) {
      prev_state = s;
      last_led_ms = now;
    }
  }
}

// DMA on last slot -> stop & free buf
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM1) {
    HAL_TIM_PWM_Stop_DMA(htim, TIM_CHANNEL_1);
    led_busy = false;
  }
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */
  failsafe();

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  init_can();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    static uint32_t last_blink = 0;

    // status LED, 1 Hz
    if (HAL_GetTick() - last_blink >= 500) {
      last_blink = HAL_GetTick();
      HAL_GPIO_TogglePin(ONBOARD_LED_GPIO_Port, ONBOARD_LED_Pin);
    }

    poll_can_rx();

    // no state msg from sender in time -> estop
    if (!state_valid ||
        (HAL_GetTick() - last_state_rx_ms) > CAN_CMD_TIMEOUT_MS) {
      failsafe();
    }

    // update the state
    led_update(boat_state);
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 20;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  // LED high on error
  HAL_GPIO_WritePin(ONBOARD_LED_GPIO_Port, ONBOARD_LED_Pin, GPIO_PIN_SET);
  while (1) {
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
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */