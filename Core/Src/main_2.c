/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @target         : STM32F103C8T6
 * @strategy       : Logic Optimized for Final Map (Charging + Dead End Handling)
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
// 定义小车运行状态
typedef enum {
    STATE_TRACKING,       // 正常前向循迹
    STATE_PRE_ALIGN,      // 遇到横杠，减速确认
    STATE_REVERSE_ALIGN,  // 确认是充电桩，后侧循迹倒车对准
    STATE_CHARGING,       // 停车充电
    STATE_LEAVING,        // 盲跑离开充电桩
    STATE_EVADE           // 遇到全白（死路/脱线），倒车找线
} CarState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ==========================================
// 1. 运动控制参数
// ==========================================
#define BASE_SPEED      400   // 正常巡线速度
#define SLOW_SPEED      250   // 预对准/减速速度
#define REVERSE_SPEED   300   // 倒车速度
#define EVADE_SPEED     350   // 脱困倒车速度

#define PWM_MAX_SPEED   1000  

#define KICK_START_DURATION  50   
#define KICK_START_PWM       800  

// 充电参数
#define CHARGE_TIME_MS       3000 // 模拟充电时间 3秒
#define LEAVE_TIME_MS        600  // 离开充电桩盲跑时间
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

// 状态机全局变量
CarState_t current_state = STATE_TRACKING;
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

  // Kick-Start 逻辑：检测从0突变到非0时给一个短暂脉冲
  if (left_speed != 0 && g_prev_left_speed == 0) {
      g_left_kick_start_tick = current_tick;
  }
  if ((current_tick - g_left_kick_start_tick) < KICK_START_DURATION && left_speed != 0) {
      final_left = (left_speed > 0) ? KICK_START_PWM : -KICK_START_PWM;
  }

  if (right_speed != 0 && g_prev_right_speed == 0) {
      g_right_kick_start_tick = current_tick;
  }
  if ((current_tick - g_right_kick_start_tick) < KICK_START_DURATION && right_speed != 0) {
      final_right = (right_speed > 0) ? KICK_START_PWM : -KICK_START_PWM;
  }
  
  Set_Single_Motor(&htim3, TIM_CHANNEL_1, &htim3, TIM_CHANNEL_2, final_left); // 左轮
  Set_Single_Motor(&htim4, TIM_CHANNEL_3, &htim3, TIM_CHANNEL_4, final_right); // 右轮
  
  g_prev_left_speed = left_speed;
  g_prev_right_speed = right_speed;
}

void Motor_Init(void) {
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET); // STBY Pin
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
  // 注意：PB7是右后，PB3是左后，映射到 bit0-bit4 保持左右一致性
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) sensor_val |= (1 << 0); // D0 (右后)
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_SET) sensor_val |= (1 << 1); 
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET) sensor_val |= (1 << 2); 
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET) sensor_val |= (1 << 3); 
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) sensor_val |= (1 << 4); // D4 (左后)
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
  if (sum_active == 0) return last_error; // 丢失信号时保持上一状态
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
  
  Motor_Init(); 
  PID_Init(); 

  while (1)
  {
    uint8_t front_sensors = Read_Front_Sensors();
    uint8_t rear_sensors = 0; 
    
    int16_t deviation = 0;
    int16_t correction = 0;
    
    switch (current_state)
    {
      // ----------------------------------------------------------------
      // 状态 1: 正常循迹 (TRACKING)
      // ----------------------------------------------------------------
      case STATE_TRACKING:
        // 特殊情况检查
        if (front_sensors == 0x1F) { // 全黑 (11111) -> 可能是横杠/充电桩
          current_state = STATE_PRE_ALIGN; 
        } 
        else if (front_sensors == 0x00) { // 全白 (00000) -> 肯定是死路或脱线
          PID_Init(); // 重置PID，准备倒车
          Set_Motor_Speed(0, 0); // 短暂急停
          HAL_Delay(50);
          current_state = STATE_EVADE;
        } 
        else {
          // 正常PID逻辑
          deviation = Calculate_Deviation(front_sensors);
          correction = PID_Calculate(deviation);
          Set_Motor_Speed(BASE_SPEED + correction, BASE_SPEED - correction);
        }
        break;

      // ----------------------------------------------------------------
      // 状态 2: 预对准/减速判断 (PRE_ALIGN)
      // ----------------------------------------------------------------
      case STATE_PRE_ALIGN:
        // 遇到全黑后减速，判断接下来是全白(误判)还是中间黑(真充电桩)
        Set_Motor_Speed(SLOW_SPEED, SLOW_SPEED);
        
        if (front_sensors == 0x00) { 
          // 全黑之后立刻全白 -> 只是T型路口或误判 -> 触发脱困倒车，回到线上
          current_state = STATE_EVADE;
        } 
        else if (front_sensors == 0x04 || front_sensors == 0x0E || front_sensors == 0x0C || front_sensors == 0x06) {
          // 检测到中间有黑线 (00100, 01110等) -> 确认为充电桩
          Set_Motor_Speed(0, 0); // 刹车
          HAL_Delay(200);        // 等待稳住
          PID_Init();            // 重置PID给倒车用
          current_state = STATE_REVERSE_ALIGN;
        }
        // 否则保持 SLOW_SPEED 继续走，直到确认是全白还是中间黑
        break;

      // ----------------------------------------------------------------
      // 状态 3: 倒车入库 (REVERSE_ALIGN) - 核心功能
      // ----------------------------------------------------------------
      case STATE_REVERSE_ALIGN:
        rear_sensors = Read_Rear_Sensors();
        
        // 如果前传感器重新压到全黑(横杠)，说明屁股已经对准了，头也回正了
        if (front_sensors == 0x1F || front_sensors == 0x0E) { 
            Set_Motor_Speed(0, 0);
            current_state = STATE_CHARGING;
            state_timer = HAL_GetTick(); // 记录充电开始时间
        } 
        else {
            // 后侧PID逻辑
            // 注意：倒车时，如果后传感器偏左，车屁股要向右修正，相当于右轮倒得快，左轮倒得慢
            // 我们的PID_Calculate: 左偏(偏差负) -> Output负
            // Set_Speed逻辑: Left = Base+Corr, Right = Base-Corr
            // 倒车时 Base是负数。
            // 假设 Base = -300. 偏差 -10. Corr = -100.
            // Left = -300 + (-100) = -400 (倒更快). Right = -300 - (-100) = -200 (倒更慢).
            // 左轮倒更快，车屁股向右甩。符合逻辑！
            // 所以直接套用 PID 即可，只需把 Base 改为负数。
            
            deviation = Calculate_Deviation(rear_sensors);
            correction = PID_Calculate(deviation);
            
            // 注意：这里为了倒车稳定，修正量可以适当缩小系数，或者使用一套独立的PID参数
            // 这里复用前侧PID参数
            Set_Motor_Speed(-REVERSE_SPEED + correction, -REVERSE_SPEED - correction);
        }
        break;

      // ----------------------------------------------------------------
      // 状态 4: 模拟充电 (CHARGING)
      // ----------------------------------------------------------------
      case STATE_CHARGING:
        Set_Motor_Speed(0, 0);
        if (HAL_GetTick() - state_timer > CHARGE_TIME_MS) {
            current_state = STATE_LEAVING;
            state_timer = HAL_GetTick();
        }
        break;

      // ----------------------------------------------------------------
      // 状态 5: 离开充电桩 (LEAVING)
      // ----------------------------------------------------------------
      case STATE_LEAVING:
        // 盲跑一段距离冲出横杠
        Set_Motor_Speed(BASE_SPEED, BASE_SPEED);
        if (HAL_GetTick() - state_timer > LEAVE_TIME_MS) {
            current_state = STATE_TRACKING;
        }
        break;

      // ----------------------------------------------------------------
      // 状态 6: 脱困/死路倒车 (EVADE)
      // ----------------------------------------------------------------
      case STATE_EVADE:
        // 遇到死路全白，一直倒车
        rear_sensors = Read_Rear_Sensors();
        Set_Motor_Speed(-EVADE_SPEED, -EVADE_SPEED); // 直线倒车
        
        // 直到后侧传感器捕捉到任意黑线
        if (rear_sensors != 0x00) {
           Set_Motor_Speed(0, 0);
           HAL_Delay(100);
           PID_Init();
           current_state = STATE_TRACKING; // 恢复正常循迹
        }
        break;
    }

    HAL_Delay(10); // 循环间隔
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