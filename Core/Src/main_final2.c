/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : 决赛大圈策略版 - 优先级切换逻辑 + 倒退对准
 * @logic          : 1. 开局充电2min 2. 充电桩对准(检测全黑后倒退) 
 * 3. 左右优先自动切换：左下->左上(左优先), 左上->左下(右优先)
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
#define KICK_SPEED        750    // 起步脉冲速度
#define KICK_TIME_MS      120    // 脉冲持续时间
#define FIRST_CHARGE_MS   120000 // 开局充电2分钟
#define NORMAL_CHARGE_MS  5000   // 途中停车充电时长
#define IGNORE_TIME_MS    600    // 离开充电桩时的盲跑时长 (含Kick-start)
#define REVERSE_SPEED     -300   // 倒退对准速度
#define REVERSE_TIME_MS   250    // 倒退时长，用于让线圈对准充电桩中心

// 传感器权重
#define W_L2  -43 
#define W_L1  -15 
#define W_M    0  
#define W_R1   15 
#define W_R2   43 

/* --- 状态机与策略定义 --- */
typedef enum {
    STATE_IDLE = 0,
    STATE_START_CHARGE,    
    STATE_FOLLOWING,       
    STATE_ADJUST_REVERSE,  // 倒退对准
    STATE_RECHARGING,      
    STATE_EXIT_STATION     
} CarState_t;

typedef enum {
    PRIORITY_LEFT = 0,     // 贴左运行（下半圈）
    PRIORITY_RIGHT = 1     // 贴右运行（上半圈）
} DrivePriority_t;

/* --- 全局变量 --- */
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

CarState_t current_state = STATE_IDLE;
DrivePriority_t current_priority = PRIORITY_LEFT; // 初始为左优先

uint32_t state_timer = 0;       
float Kp = 6.0f, Kd = 25.0f;
int16_t last_error = 0;

/* --- 函数声明 --- */
void SystemClock_Config(void);
void Error_Handler(void);
void Motor_Init(void);
void Set_Motor_Speed(int16_t left, int16_t right);
uint8_t Read_Five_Sensors(void);
float Calculate_Priority_Error(uint8_t sensor_state, DrivePriority_t priority);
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
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) val |= (1 << 0); // L2
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) val |= (1 << 1); // L1
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) val |= (1 << 2); // M
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) val |= (1 << 3); // R1
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) val |= (1 << 4); // R2
    return val;
}

/**
 * @brief 带优先级的加权误差计算
 * 在经过Y型路口或分叉口时，强制过滤掉非优先侧的信号，确保小车走大圈
 */
float Calculate_Priority_Error(uint8_t sensor_state, DrivePriority_t priority) {
    // 1. 丢线处理：保持上一次的方向
    if (sensor_state == 0x00) return (last_error > 0) ? 50.0f : -50.0f; 

    // 2. 优先级过滤：如果处于分叉口（多路信号），屏蔽干扰侧
    if (priority == PRIORITY_LEFT) {
        // 如果左侧（L2或L1）有黑线，忽略右侧（R1, R2）信号，防止被吸入分叉口
        if (sensor_state & 0x03) sensor_state &= 0x07; 
    } else {
        // 如果右侧（R2或R1）有黑线，忽略左侧信号
        if (sensor_state & 0x18) sensor_state &= 0x1C; 
    }

    // 3. 正常加权计算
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

    // 初始状态：开局2分钟长充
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
                if (sensors == 0x1F) { // 检测到充电桩全黑 11111
                    current_state = STATE_ADJUST_REVERSE;
                    state_timer = HAL_GetTick();
                } else {
                    float err = Calculate_Priority_Error(sensors, current_priority);
                    int16_t adj = PID_Calculate(err);
                    Set_Motor_Speed(BASE_SPEED + adj, BASE_SPEED - adj);
                }
                break;

            case STATE_ADJUST_REVERSE:
                // 动作：直直往后退，直到线圈对准
                Set_Motor_Speed(REVERSE_SPEED, REVERSE_SPEED); 
                if (HAL_GetTick() - state_timer >= REVERSE_TIME_MS) {
                    // 到达对准位置，切换下次运行的优先级策略
                    current_priority = (current_priority == PRIORITY_LEFT) ? PRIORITY_RIGHT : PRIORITY_LEFT;
                    current_state = STATE_RECHARGING;
                    state_timer = HAL_GetTick(); 
                }
                break;

            case STATE_RECHARGING:
                Set_Motor_Speed(0, 0); // 停稳进行无线充电
                if (HAL_GetTick() - state_timer >= NORMAL_CHARGE_MS) {
                    current_state = STATE_EXIT_STATION;
                    state_timer = HAL_GetTick();
                }
                break;

            case STATE_EXIT_STATION:
            {
                uint32_t elapsed = HAL_GetTick() - state_timer;
                if (elapsed < KICK_TIME_MS) {
                    Set_Motor_Speed(KICK_SPEED, KICK_SPEED); // Kick-start 克服静摩擦
                } else if (elapsed < IGNORE_TIME_MS) {
                    Set_Motor_Speed(BASE_SPEED, BASE_SPEED); // 盲跑冲出黑块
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