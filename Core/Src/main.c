/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* ======================================================================================
 * 项目简述：野火 STM32F103 指南者 + 飞特 SCSCL 六路舵机 机械手控制
 * 硬件连接：
 *   USART1 (PA9/PA10, 115200) — 调试串口 / printf 输出
 *   USART2 (PA2/PA3,   1Mbps) — 飞特舵机总线 (半双工)
 *   按键 K1: PA0  (按下=高电平)
 *   按键 K2: PC13 (按下=高电平)
 * 舵机 ID 对应关节：
 *   ID1: 大拇指关节 (旋转),  ID2: 大拇指指关节 (弯曲)
 *   ID3: 食指指关节 (弯曲, 已损坏),  ID4: 中指指关节 (弯曲)
 *   ID5: 无名指指关节 (弯曲),  ID6: 小拇指指关节 (弯曲)
 * 控制方式：K1=展示动画模式, K2=抓取模式, 再按切换回待机
 * ====================================================================================== */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>                    // printf 输出到 USART1
#include <string.h>                   // memcpy
#include <../../SCSLib/SCServo.h>     // 飞特舵机库: WritePos / SyncWritePos / setEnd

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// 系统状态枚举
typedef enum {
    STATE_IDLE = 0,
    STATE_DEMO = 1,
    STATE_GRAB  = 2
} SysState_t;

// 按键结构体（非阻塞消抖）
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t last_state;
    uint8_t stable_state;
    uint32_t debounce_time;
    uint8_t pressed;
} Key_t;

// 动画帧结构体
typedef struct {
    uint16_t pos[6];
    uint16_t duration_ms;
} AnimFrame_t;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// ======================== 可调参数（用户根据实测修改）========================
// 舵机位置范围 0~1023, 值越大=弯曲越多
#define POS_OPEN     900   // 手指张开极限位置
#define POS_CLOSE    100   // 手指闭合极限位置
// 速度: 数值×0.059=rpm, 1500≈88.5rpm, 1000≈59rpm
#define DEMO_SPEED   1500  // 展示动画运动速度 (较快, 有观赏性)
#define GRAB_SPEED   700   // 抓取速度 (低速=大扭矩, 防止脱手)
#define SERVO_COUNT  6     // 舵机总数

// 6个舵机的"伸直"位置 (已用 servoDiagnostic 验证, ID3 待修复)
// ID1 大拇指旋转 / ID2 大拇指弯曲 / ID3 食指弯曲 / ID4 中指弯曲 / ID5 无名指弯曲 / ID6 小指弯曲
static uint16_t posStraight[SERVO_COUNT] = {800, 800, 512, 700, 850, 650};

// 6个舵机的"抓取"位置 —— 每个舵机单独设定 (用户实测接触矿泉水瓶的位置)
// 注意: ID1/2/5 是值↓=弯曲, ID4/6 是值↑=弯曲 (安装方向相反)
// 如果力度不够抓不住: ID1/2/5 把值改小 20~50, ID4/6 把值改大 20~50
static uint16_t posGrab[SERVO_COUNT] = {300, 650, 224, 950, 610, 930};
//                                      ID1  ID2  ID3(坏) ID4  ID5  ID6

// ======================== 舵机运行时数据 ========================
// SyncWritePos 的参数: 一次同步发送 6 个舵机的位置/速度/时间
static uint8_t  servoID[SERVO_COUNT] = {1, 2, 3, 4, 5, 6};
static uint16_t servoPos[SERVO_COUNT];      // 当前目标位置
static uint16_t servoSpeed[SERVO_COUNT];    // 当前目标速度
static uint16_t servoTime[SERVO_COUNT];     // 当前目标时间 (0=由速度决定)

// ======================== 系统状态机 ========================
// IDLE → (K1) → DEMO → (K1) → IDLE   (展示动画)
// IDLE → (K2) → GRAB → (K2) → IDLE   (抓取)
// DEMO 和 GRAB 之间也可直接切换
static SysState_t sys_state = STATE_IDLE;

// ======================== 按键实例 (非阻塞消抖) ========================
static Key_t keyK1;     // PA0,  演示动画
static Key_t keyK2;     // PC13, 抓取

// ======================== 展示动画 (双阶段循环) ========================
// 阶段0 — ID1+3+4+5+6 同步舞动, ID2 保持伸直不动
// 阶段1 — 其他回伸直, ID2 单独往复弯曲
typedef enum {
    DEMO_PHASE_GROUP = 0,     // ID1+3+4+5+6 同步
    DEMO_PHASE_ID2   = 1      // ID2 单独
} DemoPhase_t;

// 阶段0: ID1+3+4+5+6 同步开合, ID2 保持 800
static const AnimFrame_t demoFramesGroup[] = {
    {{POS_OPEN,  800, POS_OPEN, POS_OPEN, POS_OPEN, POS_OPEN}, 250},
    {{POS_CLOSE, 800, POS_CLOSE,POS_CLOSE,POS_CLOSE,POS_CLOSE}, 250},
    {{POS_OPEN,  800, POS_OPEN, POS_OPEN, POS_OPEN, POS_OPEN}, 250},
    {{POS_CLOSE, 800, POS_CLOSE,POS_CLOSE,POS_CLOSE,POS_CLOSE}, 250},
    {{POS_OPEN,  800, POS_OPEN, POS_OPEN, POS_OPEN, POS_OPEN}, 300},
};
#define GROUP_FRAME_COUNT (sizeof(demoFramesGroup) / sizeof(demoFramesGroup[0]))

// 阶段1: ID2 单独弯曲, 其余保持伸直
static const AnimFrame_t demoFramesID2[] = {
    {{800, POS_CLOSE, 512, 700, 850, 650}, 400},
    {{800, POS_OPEN,  512, 700, 850, 650}, 400},
    {{800, POS_CLOSE, 512, 700, 850, 650}, 400},
    {{800, POS_OPEN,  512, 700, 850, 650}, 400},
};
#define ID2_FRAME_COUNT (sizeof(demoFramesID2) / sizeof(demoFramesID2[0]))

static DemoPhase_t demo_phase = DEMO_PHASE_GROUP;      // 当前阶段
static uint8_t  demo_frame_idx = 0;                  // 当前帧索引
static uint32_t demo_frame_start = 0;                // 当前帧开始时刻

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// ======================== 底板函数：STM32 HAL → 飞特库适配层 ========================

// 重定向 printf 到 USART1, 串口助手可看到调试输出
int fputc(int c, FILE *f)
{
	HAL_UART_Transmit(&huart1, (uint8_t *)&c, 1, 100);
	return c;
}

// 飞特总线发送: 将缓冲区数据通过 USART2 发送给舵机
void ftUart_Send(uint8_t *nDat , int nLen)
{
	HAL_UART_Transmit(&huart2, nDat, nLen, 100);
}

// 飞特总线接收: 从 USART2 读取舵机返回的状态包
int ftUart_Read(uint8_t *nDat, int nLen)
{
	if(HAL_OK!=HAL_UART_Receive(&huart2, nDat, nLen, 100)){
		return 0;
	}else{
		return nLen;
	}
}

// 飞特总线时序间隔 (半双工模式切换收发方向时需要)
void ftBus_Delay(void)
{
	HAL_Delay(1);
}

// ===== 按键 GPIO 初始化 (PA0=K1, PC13=K2, 浮空输入) =====
static void Key_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;     // 输入模式
    GPIO_InitStruct.Pull = GPIO_NOPULL;         // 无上下拉 (外部电路已处理)

    GPIO_InitStruct.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);     // K1: PA0

    GPIO_InitStruct.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);     // K2: PC13
}

// ===== 按键结构体初始化 (绑定GPIO, 清零状态) =====
static void Key_Init(Key_t *key, GPIO_TypeDef *port, uint16_t pin)
{
    key->port = port;
    key->pin = pin;
    key->last_state = 0;
    key->stable_state = 0;
    key->debounce_time = 0;
    key->pressed = 0;               // 按下标志初始清零
}

// ===== 按键消抖更新 (主循环每次迭代调用一次) =====
// 采用"稳定状态迁移"算法:
//   电平变化 → 记录时间戳但暂不生效
//   保持 50ms 以上 → 才认定状态已稳定
//   检测到 0→1 上升沿 → 置位 pressed 标志
static void Key_Update(Key_t *key)
{
    uint8_t reading = HAL_GPIO_ReadPin(key->port, key->pin);

    if (reading != key->last_state) {
        key->debounce_time = HAL_GetTick();     // 电平翻转, 开始计时
    }
    if ((HAL_GetTick() - key->debounce_time) > 50) {   // 消抖延迟50ms
        if (reading != key->stable_state) {
            key->stable_state = reading;         // 确认状态已稳定
            if (reading == 1) {                  // 上升沿 (按下)
                key->pressed = 1;
            }
        }
    }
    key->last_state = reading;
}

// ===== 读取按键事件 (一次性消费, 读完就清) =====
static uint8_t Key_IsPressed(Key_t *key)
{
    if (key->pressed) {
        key->pressed = 0;    // 清除标志, 避免重复触发
        return 1;
    }
    return 0;
}

// ======================== 舵机控制函数 ========================

// 所有舵机回到伸直位置 (调用 SyncWritePos 一次广播发送)
static void setAllServosStraight(void)
{
    memcpy(servoPos, posStraight, sizeof(posStraight));
    for (int i = 0; i < SERVO_COUNT; i++) {
        servoSpeed[i] = DEMO_SPEED;
        servoTime[i] = 0;               // 时间=0: 舵机按速度自行计算行程时间
    }
    SyncWritePos(servoID, SERVO_COUNT, servoPos, servoTime, servoSpeed);
    printf("[STATE] All servos -> STRAIGHT\r\n");
}

// 分步抓取: 避免手指碰撞, 按顺序执行
// 步骤1: ID3/4/5/6 四指先闭合 (SyncWritePos 同步)
// 步骤2: ID1 拇指旋转
// 步骤3: ID2 拇指指关节弯曲
static void setAllServosGrab(void)
{
    printf("[GRAB] Staged grab sequence:\r\n");

    // --- 步骤1: 食指/中指/无名指/小指 同步闭合 ---
    {
        uint8_t  ids[] = {3, 4, 5, 6};
        uint16_t pos[] = {posGrab[2], posGrab[3], posGrab[4], posGrab[5]};
        uint16_t spd[] = {GRAB_SPEED, GRAB_SPEED, GRAB_SPEED, GRAB_SPEED};
        uint16_t tim[] = {0, 0, 0, 0};
        printf("  Stage1: ID3/4/5/6 -> grab\r\n");
        SyncWritePos(ids, 4, pos, tim, spd);
    }
    HAL_Delay(600);   // 等待四指基本到位

    // --- 步骤2: 拇指旋转 ---
    printf("  Stage2: ID1 -> %d\r\n", posGrab[0]);
    WritePos(1, posGrab[0], 0, GRAB_SPEED);
    HAL_Delay(500);

    // --- 步骤3: 拇指指关节弯曲 ---
    printf("  Stage3: ID2 -> %d\r\n", posGrab[1]);
    WritePos(2, posGrab[1], 0, GRAB_SPEED);

    // 同步 servoPos 供状态跟踪
    memcpy(servoPos, posGrab, sizeof(posGrab));
    for (int i = 0; i < SERVO_COUNT; i++) {
        servoSpeed[i] = GRAB_SPEED;
        servoTime[i] = 0;
    }
}

// 展示动画: 双阶段循环 (非阻塞)
// 阶段0: ID1+3+4+5+6 同步开合, ID2 保持伸直
// 阶段1: 其余回伸直, ID2 单独弯曲
static void runDemoAnimation(void)
{
    uint32_t now = HAL_GetTick();

    if (demo_phase == DEMO_PHASE_GROUP) {
        // --- 阶段0: ID1+3+4+5+6 ---
        if (now - demo_frame_start >= demoFramesGroup[demo_frame_idx].duration_ms) {
            demo_frame_idx++;
            if (demo_frame_idx >= GROUP_FRAME_COUNT) {
                demo_phase = DEMO_PHASE_ID2;
                demo_frame_idx = 0;
                demo_frame_start = now;
                memcpy(servoPos, demoFramesID2[0].pos, sizeof(servoPos));
                for (int i = 0; i < SERVO_COUNT; i++) {
                    servoSpeed[i] = DEMO_SPEED;
                    servoTime[i] = 0;
                }
                SyncWritePos(servoID, SERVO_COUNT, servoPos, servoTime, servoSpeed);
                
    printf("[DEMO] -> ID2 phase\r\n");
            } else {
                demo_frame_start = now;
                memcpy(servoPos, demoFramesGroup[demo_frame_idx].pos, sizeof(servoPos));
                for (int i = 0; i < SERVO_COUNT; i++) {
                    servoSpeed[i] = DEMO_SPEED;
                    servoTime[i] = 0;
                }
                SyncWritePos(servoID, SERVO_COUNT, servoPos, servoTime, servoSpeed);
                
    printf("[DEMO] Group frame %d\r\n", demo_frame_idx);
            }
        }
    } else {
        // --- 阶段1: ID2 单独 ---
        if (now - demo_frame_start >= demoFramesID2[demo_frame_idx].duration_ms) {
            demo_frame_idx++;
            if (demo_frame_idx >= ID2_FRAME_COUNT) {
                demo_phase = DEMO_PHASE_GROUP;
                demo_frame_idx = 0;
                demo_frame_start = now;
                memcpy(servoPos, demoFramesGroup[0].pos, sizeof(servoPos));
                for (int i = 0; i < SERVO_COUNT; i++) {
                    servoSpeed[i] = DEMO_SPEED;
                    servoTime[i] = 0;
                }
                SyncWritePos(servoID, SERVO_COUNT, servoPos, servoTime, servoSpeed);
                
    printf("[DEMO] -> Group phase\r\n");
            } else {
                demo_frame_start = now;
                memcpy(servoPos, demoFramesID2[demo_frame_idx].pos, sizeof(servoPos));
                for (int i = 0; i < SERVO_COUNT; i++) {
                    servoSpeed[i] = DEMO_SPEED;
                    servoTime[i] = 0;
                }
                SyncWritePos(servoID, SERVO_COUNT, servoPos, servoTime, servoSpeed);
                
    printf("[DEMO] ID2 frame %d\r\n", demo_frame_idx);
            }
        }
    }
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
    /* USER CODE BEGIN 2 */
		// ==================== 用户初始化 ====================
		HAL_Delay(1000);                   // 等待舵机板供电稳定
		Key_GPIO_Init();                    // 按键 GPIO 初始化
		Key_Init(&keyK1, GPIOA, GPIO_PIN_0);
		Key_Init(&keyK2, GPIOC, GPIO_PIN_13);
		setEnd(1);                          // SCSCL 舵机使用大端字节序
		printf("[INIT] System ready. K1=Demo  K2=Grab\r\n");
		setAllServosStraight();             // 所有舵机先回到伸直位置
  /* USER CODE END 2 */

  /* Infinite loop */
    /* USER CODE BEGIN WHILE */
  while (1)
  {
    // --- 步骤1: 扫描按键 (非阻塞消抖) ---
    Key_Update(&keyK1);
    Key_Update(&keyK2);

    // --- 步骤2: K1 处理 (展示动画 开/关) ---
    if (Key_IsPressed(&keyK1)) {
        if (sys_state == STATE_DEMO) {
            // 已在动画模式 → 关闭, 恢复伸直
            sys_state = STATE_IDLE;
            setAllServosStraight();

        } else {
            // 进入动画模式, 从 ID1+3+4+5+6 阶段开始
            sys_state = STATE_DEMO;
            
demo_phase = DEMO_PHASE_GROUP;
            demo_frame_idx = 0;
            demo_frame_start = HAL_GetTick();
            printf("[STATE] -> DEMO\r\n");
            memcpy(servoPos, demoFramesGroup[0].pos, sizeof(servoPos));
            for (int i = 0; i < SERVO_COUNT; i++) {
                servoSpeed[i] = DEMO_SPEED;
                servoTime[i] = 0;
            }
            SyncWritePos(servoID, SERVO_COUNT, servoPos, servoTime, servoSpeed);
        }
    }

    // --- 步骤3: K2 处理 (抓取 开/关) ---
    if (Key_IsPressed(&keyK2)) {
        if (sys_state == STATE_GRAB) {
            // 已在抓取模式 → 松开, 恢复伸直
            sys_state = STATE_IDLE;
            setAllServosStraight();

        } else {
            // 进入抓取模式, 所有手指按比例闭合
            sys_state = STATE_GRAB;
            setAllServosGrab();
            printf("[STATE] -> GRAB\r\n");

        }
    }

    // --- 步骤4: 如果当前在动画模式, 执行帧更新 (非阻塞) ---
    if (sys_state == STATE_DEMO) {
        runDemoAnimation();
    }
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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
  /** Initializes the CPU, AHB and APB buses clocks
  */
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

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 1000000;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
