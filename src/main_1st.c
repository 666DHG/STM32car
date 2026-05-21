/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @target         : STM32F103C8T6
 * @strategy       : Inner Loop Only (No Attack/Return)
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
typedef struct {
    uint32_t buffer[20]; 
    uint8_t head;
} MovingWindow_t;

// StrategyState_t 已移除，小车只在内圈循迹
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ==========================================
// 1. 运动控制参数
// ==========================================
// 使用您最新的 BASE_SPEED 300
#define BASE_SPEED      300   
#define PWM_MAX_SPEED   1000  

#define KICK_START_DURATION  50   
#define KICK_START_PWM       800  

// ==========================================
// 2. 充电与检测参数 (已更新为您最新配置)
// ==========================================
#define MAX_CHARGE_TIME_MS   15000 
#define LEAVE_TIME_MS        1500  // 离开盲跑时长 1秒

#define WINDOW_SIZE          15     
#define ADC_OVERSAMPLE_CNT   32     // 过采样 32 次

// 阈值使用您的最新配置
#define SLOPE_THRESHOLD_LONG 40     
#define SLOPE_THRESHOLD_PRE  15     
#define SLOPE_FULL_LIMIT     2      
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern ADC_HandleTypeDef hadc1;

// PID 
float Kp = 15.0f; 
float Ki = 0.0f;  
float Kd = 40.0f; 
int16_t last_error = 0; 

// ADC & 充电
MovingWindow_t g_adc_window = {0};
uint32_t g_charge_start_tick = 0;
uint32_t g_full_charge_counter = 0; 

// 状态机
typedef enum {
  STATE_TRACKING,        
  STATE_CHARGING,        
  STATE_LEAVING_STATION, 
  STATE_STOPPED          
} CarAction_t;

CarAction_t g_car_action = STATE_TRACKING; 

// 启动逻辑
int16_t g_prev_left_speed = 0;
int16_t g_prev_right_speed = 0;
uint32_t g_left_kick_start_tick = 0;
uint32_t g_right_kick_start_tick = 0;

// 解决窗口初始化/重置问题
uint8_t g_is_adc_window_init = 0; 

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Motor_Init(void);
void Set_Motor_Speed(int16_t left_speed, int16_t right_speed);
uint8_t Read_Front_Sensors(void);

int16_t Calculate_Deviation(uint8_t sensor_value);
int16_t PID_Calculate(int16_t deviation);
void PID_Init(void);

uint32_t Get_Filtered_ADC(void);
void Window_Push(uint32_t val);
uint32_t Window_Get_Oldest(void);

void Window_Reset(uint32_t val); 
uint8_t Check_Charging_Signal(int32_t *out_slope); 
uint8_t Is_Battery_Full(int32_t slope); 

// Error_Handler 原型 (修复链接错误)
void Error_Handler(void); 
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// --- ADC 处理 ---
uint32_t Get_Filtered_ADC(void) {
    uint32_t sum = 0;
    for (int i = 0; i < ADC_OVERSAMPLE_CNT; i++) {
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 2) == HAL_OK) {
            sum += HAL_ADC_GetValue(&hadc1);
        }
    }
    return sum / ADC_OVERSAMPLE_CNT;
}

void Window_Push(uint32_t val) {
    g_adc_window.buffer[g_adc_window.head] = val;
    g_adc_window.head = (g_adc_window.head + 1) % WINDOW_SIZE;
}

uint32_t Window_Get_Oldest(void) {
    return g_adc_window.buffer[g_adc_window.head];
}

/**
 * @brief 强制重置 ADC 窗口的基线
 */
void Window_Reset(uint32_t val) {
    for(int i = 0; i < WINDOW_SIZE; i++) {
        g_adc_window.buffer[i] = val;
    }
    g_adc_window.head = 0;
    g_is_adc_window_init = 1;
}


/**
 * @brief 改进版充电检测 (滑窗积分法)
 */
uint8_t Check_Charging_Signal(int32_t *out_slope)
{
    uint32_t current_adc = Get_Filtered_ADC();
    
    if (!g_is_adc_window_init) return 0; 

    uint32_t old_adc = Window_Get_Oldest();
    Window_Push(current_adc);

    int32_t delta_long = (int32_t)current_adc - (int32_t)old_adc;
    
    if (out_slope != NULL) *out_slope = delta_long;

    // 使用最新的阈值
    if (delta_long > SLOPE_THRESHOLD_LONG) return 2; 
    if (delta_long > SLOPE_THRESHOLD_PRE)  return 1; 

    return 0;
}

// --- 满电判断 ---
uint8_t Is_Battery_Full(int32_t slope) {
    if (slope < SLOPE_FULL_LIMIT) { 
        g_full_charge_counter++;
    } else {
        g_full_charge_counter = 0;
    }                                                                                                                                                                                                                                       
    
    if (g_full_charge_counter > 50) { // 约 500ms 持续平缓
        return 1;
    }
    return 0;
}

// Set_Single_Motor, Set_Motor_Speed, Motor_Init (保持不变，省略)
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

  if (left_speed != 0) {
    if (g_prev_left_speed == 0) g_left_kick_start_tick = current_tick;
    if ((current_tick - g_left_kick_start_tick) < KICK_START_DURATION)
      final_left = (left_speed > 0) ? KICK_START_PWM : -KICK_START_PWM;
  }
  if (right_speed != 0) {
    if (g_prev_right_speed == 0) g_right_kick_start_tick = current_tick;
    if ((current_tick - g_right_kick_start_tick) < KICK_START_DURATION)
      final_right = (right_speed > 0) ? KICK_START_PWM : -KICK_START_PWM;
  }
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
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) sensor_val |= (1 << 0);
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) sensor_val |= (1 << 1);
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) sensor_val |= (1 << 2);
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) sensor_val |= (1 << 3);
  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) sensor_val |= (1 << 4);
  return sensor_val;
}

int16_t Calculate_Deviation(uint8_t sensor_value) {
  int weights[5] = {43, 15, 0, -15, -43};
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
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  SystemClock_Config(); // 修复的函数调用

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM4_Init(); 
  MX_ADC1_Init();
  
  /* USER CODE BEGIN 2 */
  Motor_Init(); 
  PID_Init(); 
  
  // 初始化 ADC 窗口基线
  uint32_t initial_adc = Get_Filtered_ADC();
  Window_Reset(initial_adc);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t sensors = Read_Front_Sensors();
    int32_t current_slope = 0;
    
    uint8_t charge_signal = Check_Charging_Signal(&current_slope);

    switch (g_car_action)
    {
      case STATE_TRACKING:
        {
          // 1. 优先处理充电识别
          if (charge_signal == 2) {
            Set_Motor_Speed(0, 0);
            g_charge_start_tick = HAL_GetTick();
            g_car_action = STATE_CHARGING;
            g_full_charge_counter = 0;
            break;
          }

          // 2. 正常 PID 循迹 (无战术逻辑，忽略所有岔路)
          int16_t deviation = Calculate_Deviation(sensors);
          int16_t correction = PID_Calculate(deviation);
          int16_t base_speed = BASE_SPEED;
          
          if (charge_signal == 1) base_speed = BASE_SPEED / 2;

          Set_Motor_Speed(base_speed + correction, base_speed - correction);
        }
        break;

      case STATE_CHARGING:
        Set_Motor_Speed(0, 0);
        
        uint8_t is_full = Is_Battery_Full(current_slope);
        uint8_t is_timeout = (HAL_GetTick() - g_charge_start_tick > MAX_CHARGE_TIME_MS);

        if (is_full || is_timeout)
        {
            g_charge_start_tick = HAL_GetTick();
            g_car_action = STATE_LEAVING_STATION;
        }
        break;
        
      case STATE_LEAVING_STATION:
        {
          // PID 循迹离开充电区
          int16_t deviation_leave = Calculate_Deviation(sensors);
          int16_t correction_leave = PID_Calculate(deviation_leave);
          
          int16_t base_speed_leave = BASE_SPEED; 
          
          Set_Motor_Speed(base_speed_leave + correction_leave, base_speed_leave - correction_leave);
          
          if ((HAL_GetTick() - g_charge_start_tick) > LEAVE_TIME_MS)
          {
              // 离开时重置 ADC 窗口，防止走走停停复发
              uint32_t current_adc_val = Get_Filtered_ADC();
              Window_Reset(current_adc_val); 
              
              PID_Init(); 
              g_car_action = STATE_TRACKING;
          }
        }
        break;
        
      default:
        Set_Motor_Speed(0, 0);
        break;
    }
  HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  * @note 修复的函数定义 (用于解决链接错误)
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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
  
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV8;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// --- 其他初始化和驱动函数定义放在这里 ---

/* USER CODE END 4 */

/**
  * @brief This function is executed in case of error occurrence.
  * @retval None
  * @note 修复的函数定义 (用于解决链接错误)
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1) {}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif