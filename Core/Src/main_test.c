/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @target         : STM32F103C8T6
 * @strategy       : Optimized Line Following (Charging and Dead End Evade)
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdlib.h> 
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// 定义小车运行状态 (恢复基础状态机)
typedef enum {
    STATE_TRACKING,       // 正常前向循迹
    STATE_PRE_ALIGN,      // 遇到横杠，减速确认/充电桩识别
    STATE_REVERSE_ALIGN,  // 后侧循迹倒车对准
    STATE_CHARGING,       // 停车充电
    STATE_LEAVING,        // 盲跑离开充电桩
    STATE_EVADE           // 死路/脱线处理 (倒车掉头)
} CarState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ==========================================
// 1. 运动控制参数
// ==========================================
#define BASE_SPEED      400   // 正常巡线速度 (调整为400)
#define SLOW_SPEED      250   // 预对准/减速速度
#define REVERSE_SPEED   300   // 倒车速度
#define EVADE_SPEED     350   // 脱困倒车速度

#define PWM_MAX_SPEED   1000  

#define KICK_START_DURATION  50   
#define KICK_START_PWM       800  

// 充电参数
#define CHARGE_TIME_MS       30000 
#define LEAVE_TIME_MS        500  

// 脱线搜索时间
#define SEARCH_TIME_MS       200 
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

// 状态机全局变量
CarState_t current_state = STATE_TRACKING; // 默认从循迹开始
uint32_t state_timer = 0; // 用于状态计时

// PID 
float Kp = 15.0f; 
float Ki = 0.0f;  
float Kd = 40.0f; 
int16_t last_error = 0; 

// 启动逻辑 (Kick-Start)
int16_t g_prev_left_speed = 0;
int16_t g_prev_right_speed = 0;
uint32_t g_left_kick_start_tick = 0;
uint32_t g_right_kick_start_tick = 0;

// 脱线计时
uint32_t g_search_start_tick = 0; 

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Motor_Init(void);
void Set_Motor_Speed(int16_t left_speed, int16_t right_speed);
uint8_t Read_Front_Sensors(void);
uint8_t Read_Rear_Sensors(void); 

int16_t Calculate_Deviation(uint8_t sensor_value);
int16_t PID_Calculate(int16_t deviation);
void PID_Init(void);

void Error_Handler(void); 
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief 设置单个电机速度
 */
static void Set_Single_Motor(TIM_HandleTypeDef *htim_fwd, uint32_t ch_fwd, 
                             TIM_HandleTypeDef *htim_rev, uint32_t ch_rev, 
                             int16_t speed) 
{
  if (speed > PWM_MAX_SPEED) speed = PWM_MAX_SPEED;
  if (speed < -PWM_MAX_SPEED) speed = -PWM_MAX_SPEED;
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
  uint32_t current_tick = HAL_GetTick();
  int16_t final_left = left_speed;
  int16_t final_right = right_speed;

  // Kick-Start 逻辑
  if (left_speed != 0 && g_prev_left_speed == 0) g_left_kick_start_tick = current_tick;
  if ((current_tick - g_left_kick_start_tick) < KICK_START_DURATION && left_speed != 0)
      final_left = (left_speed > 0) ? KICK_START_PWM : -KICK_START_PWM;

  if (right_speed != 0 && g_prev_right_speed == 0) g_right_kick_start_tick = current_tick;
  if ((current_tick - g_right_kick_start_tick) < KICK_START_DURATION && right_speed != 0)
      final_right = (right_speed > 0) ? KICK_START_PWM : -KICK_START_PWM;
  
  Set_Single_Motor(&htim3, TIM_CHANNEL_1, &htim3, TIM_CHANNEL_2, final_left); 
  Set_Single_Motor(&htim4, TIM_CHANNEL_3, &htim3, TIM_CHANNEL_4, final_right); 
  
  g_prev_left_speed = left_speed;
  g_prev_right_speed = right_speed;
}

void Motor_Init(void) {
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); 
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); 
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3); 
}

uint8_t Read_Front_Sensors(void) {
  uint8_t sensor_val = 0;
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) sensor_val |= (1 << 0); // D0 (右)
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) sensor_val |= (1 << 1); 
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) sensor_val |= (1 << 2); // D2 (中)
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) sensor_val |= (1 << 3); 
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) sensor_val |= (1 << 4); // D4 (左)
  return sensor_val;
}

uint8_t Read_Rear_Sensors(void) {
  uint8_t sensor_val = 0;
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) sensor_val |= (1 << 0); // D0 (右后) PB7
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_SET) sensor_val |= (1 << 1); 
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET) sensor_val |= (1 << 2); 
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET) sensor_val |= (1 << 3); 
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) sensor_val |= (1 << 4); // D4 (左后) PB3
  return sensor_val;
}

int16_t Calculate_Deviation(uint8_t sensor_value) {
  int weights[5] = {43, 15, 0, -15, -43}; // 右正左负
  float sum_weighted = 0;
  float sum_active = 0;
  for (int i = 0; i < 5; i++) {
    if ((sensor_value >> i) & 0x01) { 
      sum_weighted += weights[i];
      sum_active++;
    }
  }
  if (sum_active == 0) return last_error; 
  return (int16_t)(sum_weighted / sum_active);
}

void PID_Init(void) { last_error = 0; }

int16_t PID_Calculate(int16_t deviation) {
  float P = deviation * Kp;
  float D = (deviation - last_error) * Kd; 
  last_error = deviation;
  int16_t output = (int16_t)(P + D);
  if (output > 800) output = 800;
  if (output < -800) output = -800;
  return output;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();
  SystemClock_Config(); 
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM4_Init(); 
  state_timer = HAL_GetTick();

  for(int i=0; i<5; i++) {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(100);
  }
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
  Motor_Init(); 
  PID_Init(); 

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint8_t front_sensors = Read_Front_Sensors(); // 读取传感器
    int16_t deviation = Calculate_Deviation(front_sensors); // 计算偏差

    // --- 循迹控制逻辑 ---
    if (deviation == 999 /* 丢失目标特殊值 */) {
        // 可以保持上次速度，或者执行搜线算法
    }
    
    int16_t correction = PID_Calculate(deviation); // 计算修正量
    
    int16_t left_speed, right_speed;

    // 左轮速度 = 基础速度 + 修正量 (如果偏差为正，修正量为正，左轮加速)
    left_speed = BASE_SPEED + correction;
    
    // 右轮速度 = 基础速度 - 修正量 (如果偏差为正，右轮减速)
    right_speed = BASE_SPEED - correction;

    Set_Motor_Speed(left_speed, right_speed); // 驱动电机
    
    // 控制周期延迟，防止 CPU 负载过高 (10ms 约 100Hz 控制频率)
    HAL_Delay(10);
  }
}

/**
  * @brief System Clock Configuration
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

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif