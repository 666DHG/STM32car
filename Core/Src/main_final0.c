/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : 5路循迹 + 充电桩识别 (权重优化版)
 正常循迹
 * @description    : 
 * 1. 传感器: 5路灰度 (PA0, PA1, PA2, PA3, PA4)
 * 2. 逻辑: 黑线=0(RESET), 白地=1(SET) -> 代码中已反转为 1=黑, 0=白 用于计算
 * 3. 权重: [-43, -15, 0, 15, 43]
 * 4. 充电桩: 检测到全黑/宽黑线 -> 停车充电
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"
#include <stdint.h>
#include <stdlib.h> 
#include <stdio.h>

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// --- 速度参数 ---
#define BASE_SPEED      350   // 基础直行速度
#define CHARGE_TIME_MS  5000  // 模拟充电时长 (5秒)
#define IGNORE_TIME_MS  500   // 充电后盲跑冲出黑斑的时间

// --- 传感器权重 ---
#define W_L2  -43 // 左外 (PA0)
#define W_L1  -15 // 左内 (PA1)
#define W_M    0  // 中   (PA2)
#define W_R1   15 // 右内 (PA3)
#define W_R2   43 // 右外 (PA4)

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

// PID 参数 (需要根据实际跑车情况微调)
float Kp = 6.0f;   // 权重数值变大了，Kp通常要相应减小
float Kd = 25.0f;  // 微分项，抑制震荡
int16_t last_error = 0; 

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void Error_Handler(void);
void Motor_Init(void);
void Set_Motor_Speed(int16_t left_speed, int16_t right_speed);
uint8_t Read_Five_Sensors(void);
float Calculate_Weighted_Error(uint8_t sensor_state);
int16_t PID_Calculate(float error);
void Handle_Charging_Station(void);

/* USER CODE BEGIN 0 */

// 电机底层驱动 (保持不变)
static void Set_Single_Motor(TIM_HandleTypeDef *htim_fwd, uint32_t ch_fwd, 
                             TIM_HandleTypeDef *htim_rev, uint32_t ch_rev, 
                             int16_t speed) 
{
  if (speed > 1000) speed = 1000;
  if (speed < -1000) speed = -1000;

  if (speed > 0) {
    __HAL_TIM_SET_COMPARE(htim_fwd, ch_fwd, speed);
    __HAL_TIM_SET_COMPARE(htim_rev, ch_rev, 0);
  } else if (speed < 0) {
    __HAL_TIM_SET_COMPARE(htim_fwd, ch_fwd, 0);
    __HAL_TIM_SET_COMPARE(htim_rev, ch_rev, abs(speed));
  } else {
    __HAL_TIM_SET_COMPARE(htim_fwd, ch_fwd, 0);
    __HAL_TIM_SET_COMPARE(htim_rev, ch_rev, 0);
  }
}

void Set_Motor_Speed(int16_t left_speed, int16_t right_speed) {
  Set_Single_Motor(&htim3, TIM_CHANNEL_1, &htim3, TIM_CHANNEL_2, left_speed); 
  Set_Single_Motor(&htim4, TIM_CHANNEL_3, &htim3, TIM_CHANNEL_4, right_speed); 
}

void Motor_Init(void) {
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); 
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); 
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3); 
}


/**
 * @brief 读取5路传感器 (逻辑修正版)
 * 黑线 = 高电平 (1), 白地 = 低电平 (0)
 */
uint8_t Read_Five_Sensors(void) {
  uint8_t val = 0;
  // 检查引脚状态，如果是高电平 (SET)，说明遇到了黑线
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) val |= (1 << 0); // L2 (-43)
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) val |= (1 << 1); // L1 (-15)
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) val |= (1 << 2); // M  (0)
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) val |= (1 << 3); // R1 (15)
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) val |= (1 << 4); // R2 (43)
  return val;
}

/**
 * @brief 计算加权误差
 * 使用公式: Error = Σ(Weight * Value) / Σ(Value)
 */
float Calculate_Weighted_Error(uint8_t sensor_state) {
  int32_t sum_weighted = 0;
  int16_t active_sensors = 0;

  // 1. 如果全是白的 (0x00)，说明丢线了
  if (sensor_state == 0x00) {
    // 保持上一次的极大值，强制转弯
    return (last_error > 0) ? 50.0f : -50.0f; 
  }

  // 2. 累加权重
  if (sensor_state & (1 << 0)) { sum_weighted += W_L2; active_sensors++; } // L2
  if (sensor_state & (1 << 1)) { sum_weighted += W_L1; active_sensors++; } // L1
  if (sensor_state & (1 << 2)) { sum_weighted += W_M;  active_sensors++; } // M
  if (sensor_state & (1 << 3)) { sum_weighted += W_R1; active_sensors++; } // R1
  if (sensor_state & (1 << 4)) { sum_weighted += W_R2; active_sensors++; } // R2

  // 3. 识别充电桩/十字路口 (由Main循环调用前置判断，这里做保底)
  // 如果超过4个传感器同时黑，这里返回0让车直走，或者交给Main处理
  if (active_sensors >= 4) return 0; 

  // 4. 计算加权平均值
  return (float)sum_weighted / active_sensors;
}

int16_t PID_Calculate(float deviation) {
  // P项
  float P = deviation * Kp;
  // D项
  float D = (deviation - last_error) * Kd;
  
  last_error = deviation;
  
  int16_t output = (int16_t)(P + D);
  
  // 限幅，防止电机PWM溢出
  if (output > 600) output = 600;
  if (output < -600) output = -600;
  
  return output;
}

/**
 * @brief 充电处理函数
 */
void Handle_Charging_Station(void) {
  // 1. 停车
  Set_Motor_Speed(0, 0);
  
  // 2. 模拟充电 (延时)
  HAL_Delay(CHARGE_TIME_MS);
  
  // 3. 冲出识别区
  // 充电桩通常是一个大黑块，如果充完电直接循迹，可能又会判定为“全黑”再次停车
  // 所以需要盲跑一段距离
  Set_Motor_Speed(BASE_SPEED, BASE_SPEED);
  HAL_Delay(IGNORE_TIME_MS);
}

/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();

  Motor_Init();
  
  // 启动缓冲
  Set_Motor_Speed(0, 0);
  HAL_Delay(1000);

  last_error = 0;

  while (1)
  {
    // 1. 读取传感器状态
    uint8_t raw_sensors = Read_Five_Sensors();

    // 2. 充电桩识别 (严格判定：五路全黑 11111 = 0x1F)
    if (raw_sensors == 0x1F) { 
        Handle_Charging_Station();
        last_error = 0; 
        continue; 
    }

    // 3. 正常循迹 PID 计算 (保持不变)
    float error = Calculate_Weighted_Error(raw_sensors);
    int16_t correction = PID_Calculate(error);

    // 4. 电机输出 (保持不变)
    int16_t left_motor  = BASE_SPEED + correction;
    int16_t right_motor = BASE_SPEED - correction;

    Set_Motor_Speed(left_motor, right_motor);

    HAL_Delay(10); 
  }
}

/* --------------------------------------------------------------------------
 * Error Handler & Clock Config (Keep as provided)
 * -------------------------------------------------------------------------- */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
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

void Error_Handler(void)
{
  __disable_irq();
  Set_Motor_Speed(0, 0); 
  while (1) {}
}