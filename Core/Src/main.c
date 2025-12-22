/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : 最终策略版 - 修复链接报错 (补全系统函数)
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "adc.h"
#include <stdint.h>
#include <stdlib.h> 

/* Private define ------------------------------------------------------------*/
/* --- 核心巡线参数 --- */
#define BASE_SPEED        400   
#define KICK_SPEED        750    
#define KICK_TIME_MS      120    
#define FIRST_CHARGE_MS   60000 // 决赛规则：开局等待2分钟充电
#define NORMAL_CHARGE_MS  25000   
#define IGNORE_TIME_MS    600   // 增加盲跑时间，确保离开大黑块

// 传感器权重
#define W_L2  -43 
#define W_L1  -15 
#define W_M    0  
#define W_R1   15 
#define W_R2   43 

/* Private types -------------------------------------------------------------*/
typedef enum {
    STATE_IDLE = 0,
    STATE_START_CHARGE,    
    STATE_FOLLOWING,       
    STATE_RECHARGING,      
    STATE_EXIT_STATION     
} CarState_t;

typedef enum {
    PRIORITY_LEFT = 0,     // 顺时针下半圈：贴左
    PRIORITY_RIGHT = 1     // 顺时针上半圈：贴右
} DrivePriority_t;

/* Private variables ---------------------------------------------------------*/
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

CarState_t current_state = STATE_IDLE;
DrivePriority_t current_priority = PRIORITY_LEFT; 

uint32_t state_timer = 0;       
float Kp = 6.0f, Kd = 25.0f;
int16_t last_error = 0;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void Motor_Init(void);
void Set_Motor_Speed(int16_t left, int16_t right);
uint8_t Read_Five_Sensors(void);
float Calculate_Priority_Error(uint8_t sensor_state, DrivePriority_t priority);
int16_t PID_Calculate(float error);

/* USER CODE BEGIN 0 */

/* --- 电机底层驱动 --- */
static void Set_Single_Motor(TIM_HandleTypeDef *htim_fwd, uint32_t ch_fwd, 
                             TIM_HandleTypeDef *htim_rev, uint32_t ch_rev, int16_t speed) {
    if (speed > 1000) speed = 1000;
    if (speed < -1000) speed = -1000;
    if (speed >= 0) {
        __HAL_TIM_SET_COMPARE(htim_fwd, ch_fwd, speed);
        __HAL_TIM_SET_COMPARE(htim_rev, ch_rev, 0);
    } else {
        __HAL_TIM_SET_COMPARE(htim_fwd, ch_fwd, 0);
        __HAL_TIM_SET_COMPARE(htim_rev, ch_rev, abs(speed));
    }
}

void Set_Motor_Speed(int16_t left, int16_t right) {
    Set_Single_Motor(&htim3, TIM_CHANNEL_1, &htim3, TIM_CHANNEL_2, left); 
    Set_Single_Motor(&htim4, TIM_CHANNEL_3, &htim3, TIM_CHANNEL_4, right); 
}

void Motor_Init(void) {
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); 
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); 
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); 
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3); 
}

/* --- 传感器逻辑 --- */
uint8_t Read_Five_Sensors(void) {
    uint8_t val = 0;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) val |= (1 << 0);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) val |= (1 << 1);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) val |= (1 << 2);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) val |= (1 << 3);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) val |= (1 << 4);
    return val;
}

float Calculate_Priority_Error(uint8_t sensor_state, DrivePriority_t priority) {
    if (sensor_state == 0x00) return (last_error > 0) ? 50.0f : -50.0f; 

    if (priority == PRIORITY_LEFT) {
        if (sensor_state & 0x03) sensor_state &= 0x07; 
    } else {
        if (sensor_state & 0x18) sensor_state &= 0x1C; 
    }

    int32_t sum_weighted = 0;
    int16_t active_sensors = 0;
    if (sensor_state & (1 << 0)) { sum_weighted += W_L2; active_sensors++; }
    if (sensor_state & (1 << 1)) { sum_weighted += W_L1; active_sensors++; }
    if (sensor_state & (1 << 2)) { sum_weighted += W_M;  active_sensors++; }
    if (sensor_state & (1 << 3)) { sum_weighted += W_R1; active_sensors++; }
    if (sensor_state & (1 << 4)) { sum_weighted += W_R2; active_sensors++; }
    
    return (float)sum_weighted / (float)active_sensors;
}

int16_t PID_Calculate(float error) {
    int16_t output = (int16_t)(error * Kp + (error - last_error) * Kd);
    last_error = (int16_t)error;
    return output;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  
  Motor_Init();

  current_state = STATE_START_CHARGE;
  state_timer = HAL_GetTick();

  while (1)
  {
    uint8_t sensors = Read_Five_Sensors();

    switch (current_state) {
        case STATE_START_CHARGE:
            Set_Motor_Speed(0, 0);
            if (HAL_GetTick() - state_timer >= FIRST_CHARGE_MS) {
                current_state = STATE_EXIT_STATION;
                state_timer = HAL_GetTick();
            }
            break;

        case STATE_FOLLOWING:
            if (sensors == 0x1F) { 
                current_priority = (current_priority == PRIORITY_LEFT) ? PRIORITY_RIGHT : PRIORITY_LEFT;
                current_state = STATE_RECHARGING;
                state_timer = HAL_GetTick();
            } else {
                float err = Calculate_Priority_Error(sensors, current_priority);
                int16_t adj = PID_Calculate(err);
                Set_Motor_Speed(BASE_SPEED - adj, BASE_SPEED + adj);
            }
            break;

        case STATE_RECHARGING:
            Set_Motor_Speed(0, 0);
            if (HAL_GetTick() - state_timer >= NORMAL_CHARGE_MS) {
                current_state = STATE_EXIT_STATION;
                state_timer = HAL_GetTick();
            }
            break;

        case STATE_EXIT_STATION:
        {
            uint32_t elapsed = HAL_GetTick() - state_timer;
            if (elapsed < KICK_TIME_MS) {
                Set_Motor_Speed(KICK_SPEED, KICK_SPEED); 
            } else if (elapsed < IGNORE_TIME_MS) {
                Set_Motor_Speed(BASE_SPEED, BASE_SPEED); 
            } else {
                current_state = STATE_FOLLOWING;
                last_error = 0; 
            }
            break;
        }
        default: break;
    }
    HAL_Delay(5); 
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  Set_Motor_Speed(0, 0);
  while (1)
  {
  }
}