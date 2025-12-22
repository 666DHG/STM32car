/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @target         : STM32F103C8T6
 * @strategy       : Strict 3-Sensor Logic (Ignore D0/D3 completely)
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"
#include <stdint.h>
#include <stdlib.h> 

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// --- 速度参数 ---
#define BASE_SPEED      350   // 基础速度
#define MAX_SPEED       600
#define MIN_SPEED       -400

// --- 电机物理平衡微调 (关键！) ---
// 如果直行时车总是偏向一边，说明两个电机体质不一样。
// 比如车总是往左偏(右轮快)，就把右轮系数调小一点 (e.g., 0.95f)
#define LEFT_MOTOR_TRIM  1.0f 
#define RIGHT_MOTOR_TRIM 1.0f 

// --- 误差权重定义 ---
// 逻辑约定：正数代表线在右边(需右转)，负数代表线在左边(需左转)
#define ERR_CENTER       0    // D2 (中)
#define ERR_RIGHT_SMALL  25   // D1 (右内) -> 需右转 -> PID输出正数
#define ERR_LEFT_LARGE   -50  // D4 (左外) -> 需左转 -> PID输出负数
#define ERR_LEFT_GAP     -25  // 盲区 (推测在D3位置)
#define ERR_RIGHT_EXTREME 70  // 极度右偏 (推测在D0位置)

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

// PID 参数
float Kp = 12.0f;  
float Kd = 0.0f;  // 微分项大一点，防止在盲区震荡
int16_t last_error = 0; 
int8_t last_trend = 0; // -1:左, 1:右, 0:中

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void Motor_Init(void);
void Set_Motor_Speed(int16_t left_speed, int16_t right_speed);
uint8_t Read_Front_Sensors(void);
int16_t Calculate_Asymmetric_Error(uint8_t sensor_val);
int16_t PID_Calculate(int16_t deviation);
void Error_Handler(void);

/* USER CODE BEGIN 0 */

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
  // 乘上微调系数，解决电机个体差异
  int16_t final_l = (int16_t)(left_speed * LEFT_MOTOR_TRIM);
  int16_t final_r = (int16_t)(right_speed * RIGHT_MOTOR_TRIM);

  Set_Single_Motor(&htim3, TIM_CHANNEL_1, &htim3, TIM_CHANNEL_2, final_l); 
  Set_Single_Motor(&htim4, TIM_CHANNEL_3, &htim3, TIM_CHANNEL_4, final_r); 
}

void Motor_Init(void) {
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); 
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); 
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3); 
}

/**
 * @brief 纯净的传感器读取函数
 * 即使 PA0 和 PA3 坏了乱跳，这里也绝对不会读它们
 */
uint8_t Read_Front_Sensors(void) {
  uint8_t sensor_val = 0;
  
  // 1. 忽略 PA0 (D0 - 坏) -> 永远视为0
  
  // 2. 读取 PA1 (D1 - 好) -> 放入 bit 1
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) sensor_val |= (1 << 1); 
  
  // 3. 读取 PA2 (D2 - 好) -> 放入 bit 2
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) sensor_val |= (1 << 2); 
  
  // 4. 忽略 PA3 (D3 - 坏) -> 永远视为0
  
  // 5. 读取 PA4 (D4 - 好) -> 放入 bit 4
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) sensor_val |= (1 << 4); 
  
  return sensor_val;
}

int16_t Calculate_Asymmetric_Error(uint8_t val) {
  // 注意：传入的 val 只有 bit 1, 2, 4 可能为 1，其他位全是 0
  
  switch (val) {
    // --- 居中 ---
    case 0x04: // [0 0 1 0 0] 只有 D2
      last_trend = 0;
      return ERR_CENTER; // 0

    // --- 偏左 (线在右边 D1) ---
    case 0x02: // [0 0 0 1 0] 只有 D1
    case 0x06: // [0 0 1 1 0] D2 + D1
      last_trend = 1; // 记录：线往右边去了
      return ERR_RIGHT_SMALL; // 返回正值 (25)

    // --- 偏右 (线在左边 D4) ---
    case 0x10: // [1 0 0 0 0] 只有 D4
    case 0x14: // [1 0 1 0 0] D4 + D2 (跨越盲区)
      last_trend = -1; // 记录：线往左边去了
      return ERR_LEFT_LARGE; // 返回负值 (-50)

    // --- 全白 (脱线处理) ---
    case 0x00:
      return last_error;
      // if (last_trend == 1) {
      //     // 上次线在右边(D1)，现在没了 -> 肯定跑去 D0 区域了
      //     return ERR_RIGHT_EXTREME; // 强力右转 (70)
      // }
      // else if (last_trend == -1) {
      //     // 上次线在左边(D4)，现在没了 -> 可能在 D3 盲区
      //     return ERR_LEFT_GAP; // 维持左转趋势 (-25)
      // }
      // else {
      //     return last_error; // 实在不知道，保持现状
      // }

    // --- 全黑 (横杠) ---
    case 0x16: // [1 0 1 1 0] 三个好灯全亮
      return 0; // 直行

    default:
      return last_error;
  }
}

int16_t PID_Calculate(int16_t deviation) {
  float P = deviation * Kp;
  float D = (deviation - last_error) * Kd;
  last_error = deviation;
  
  int16_t output = (int16_t)(P + D);
  
  // 输出限幅
  if (output > 800) output = 800;
  if (output < -800) output = -800;
  
  return output;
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
  Set_Motor_Speed(0, 0); 

  // 状态指示灯
  for(int i=0; i<3; i++) {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); 
    HAL_Delay(200);
  }

  // 1. 充电 30s
  HAL_Delay(30000); 

  // 2. 强制直行 0.5s (冲出起跑线)
  Set_Motor_Speed(300, 300); 
  HAL_Delay(500); 

  last_error = 0;
  last_trend = 0;

  while (1)
  {
    uint8_t raw_sensors = Read_Front_Sensors();
    int16_t error = Calculate_Asymmetric_Error(raw_sensors);
    int16_t correction = PID_Calculate(error);

    // 十字路口简单处理
    if ((raw_sensors & 0x16) == 0x16) {
        Set_Motor_Speed(250, 250); 
        HAL_Delay(50); // 时间短一点，利用惯性冲过去
        continue;
    }

    // ========================================================
    // 修正点：根据 Error 的正负号调整电机加减
    // Error > 0 (ERR_RIGHT_SMALL): 此时需要右转
    // 右转逻辑：左轮加速，右轮减速
    // ========================================================
    
    int16_t left_motor  = BASE_SPEED + correction; // 左轮 = 基准 + PID
    int16_t right_motor = BASE_SPEED - correction; // 右轮 = 基准 - PID

    Set_Motor_Speed(left_motor, right_motor);

    HAL_Delay(5); 
  }
}

// ... 保持 SystemClock_Config 和 Error_Handler 原样 ...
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
  while (1) {}
}