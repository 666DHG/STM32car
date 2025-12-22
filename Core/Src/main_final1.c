/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : 决赛状态机版本 (修正函数声明 + Kick-start)
 ******************************************************************************
 */
/* USER CODE END Header */

#include "main.h"
#include "tim.h"
#include "gpio.h"
#include <stdint.h>
#include <stdlib.h> 

/* --- 私有宏定义 --- */
#define BASE_SPEED        350   
#define KICK_SPEED        750    // 起步瞬间脉冲速度
#define KICK_TIME_MS      120    // 脉冲持续时间
#define FIRST_CHARGE_MS   120000 // 开局充电2分钟 
#define NORMAL_CHARGE_MS  5000   // 途中充电时长
#define IGNORE_TIME_MS    500    // 盲跑总时长 (含Kick-start)
#define REVERSE_SPEED     -300   // 倒退速度 (负值)
#define REVERSE_TIME_MS   250    // 倒退时长，根据线圈距离微调


#define W_L2  -43 
#define W_L1  -15 
#define W_M    0  
#define W_R1   15 
#define W_R2   43 

/* --- 状态机定义 --- */
typedef enum {
    STATE_IDLE = 0,
    STATE_START_CHARGE,    
    STATE_FOLLOWING,
    STATE_ADJUST_REVERSE,       
    STATE_RECHARGING,      
    STATE_EXIT_STATION     
} CarState_t;

/* --- 全局变量 --- */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

CarState_t current_state = STATE_IDLE;
uint32_t state_timer = 0;       
float Kp = 6.0f, Kd = 25.0f;
int16_t last_error = 0;

/* --- 函数声明 (修正: 必须在这里声明，否则编译器报错) --- */
void SystemClock_Config(void);
void Motor_Init(void);
void Set_Motor_Speed(int16_t left, int16_t right);
uint8_t Read_Five_Sensors(void);
float Calculate_Weighted_Error(uint8_t sensor_state);
int16_t PID_Calculate(float error);

/* --- 电机驱动底层 --- */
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

/* --- 核心逻辑函数 --- */
uint8_t Read_Five_Sensors(void) {
    uint8_t val = 0;
    // 黑线 = 高电平 (SET)
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) val |= (1 << 0);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) val |= (1 << 1);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) val |= (1 << 2);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) val |= (1 << 3);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) val |= (1 << 4);
    return val;
}

float Calculate_Weighted_Error(uint8_t sensor_state) {
    if (sensor_state == 0x00) return (last_error > 0) ? 50.0f : -50.0f; 
    int32_t sum_weighted = 0;
    int16_t active_sensors = 0;
    if (sensor_state & (1 << 0)) { sum_weighted += W_L2; active_sensors++; }
    if (sensor_state & (1 << 1)) { sum_weighted += W_L1; active_sensors++; }
    if (sensor_state & (1 << 2)) { sum_weighted += W_M;  active_sensors++; }
    if (sensor_state & (1 << 3)) { sum_weighted += W_R1; active_sensors++; }
    if (sensor_state & (1 << 4)) { sum_weighted += W_R2; active_sensors++; }
    return (float)sum_weighted / active_sensors;
}

int16_t PID_Calculate(float error) {
    int16_t output = (int16_t)(error * Kp + (error - last_error) * Kd);
    last_error = (int16_t)error;
    return output;
}

/* --- 主循环 --- */
int main(void) {
    HAL_Init();
    SystemClock_Config(); 
    MX_GPIO_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    Motor_Init();

    // 初始状态：开局充电
    current_state = STATE_START_CHARGE;
    state_timer = HAL_GetTick();

    while (1) {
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
                    // 发现充电桩，先切换到倒退状态
                    current_state = STATE_ADJUST_REVERSE;
                    state_timer = HAL_GetTick();
                } else {
                    float err = Calculate_Weighted_Error(sensors);
                    int16_t adj = PID_Calculate(err);
                    Set_Motor_Speed(BASE_SPEED + adj, BASE_SPEED - adj);
                }
                break;

            case STATE_ADJUST_REVERSE:
                // 执行倒退逻辑
                Set_Motor_Speed(REVERSE_SPEED, REVERSE_SPEED); 
                if (HAL_GetTick() - state_timer >= REVERSE_TIME_MS) {
                    // 倒退到位，开始充电
                    current_state = STATE_RECHARGING;
                    state_timer = HAL_GetTick(); // 重置计时器给充电状态用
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
                    Set_Motor_Speed(KICK_SPEED, KICK_SPEED); // Kick-start
                } else if (elapsed < IGNORE_TIME_MS) {
                    Set_Motor_Speed(BASE_SPEED, BASE_SPEED); // 盲跑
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