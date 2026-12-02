/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32F103C8T6 + ESP8266 物联网环境监测与远程控制系统
  *
  * ---------------------------------------------------------------------------
  * 硬件接线
  *   DHT11    DATA -> PA1        （4 针裸片需在 DATA 与 3.3V 间接 4.7k）
  *   OLED     SCL  -> PB1        （软件模拟 I2C）
  *            SDA  -> PB0
  *   继电器   IN   -> PB5        （单路 3.3V，高电平触发）
  *   ESP8266  TX   -> PA3        （USART2，115200）
  *            RX   -> PA2
  *   调试串口 TX   -> PA9        （USART1，115200）
  *            RX   -> PA10
  * ---------------------------------------------------------------------------
  * 数据流
  *   DHT11 --单总线--> MCU --USART2/AT--> ESP8266 --WiFi--> Broker
  *   Broker --WiFi--> ESP8266 --USART2--> MCU --GPIO--> 继电器 / LED
  * ---------------------------------------------------------------------------
  * MQTT 主题
  *   home/temp    上行  温湿度     "T=25 H=58"
  *   home/state   上行  灯状态     "LED=1" / "LED=0"
  *   home/led     下行  控制指令   "1" / "0"
  * ---------------------------------------------------------------------------
  * 说明
  *   本工程由 STM32CubeMX 生成框架，业务代码全部写在 USER CODE 区内，
  *   在 CubeMX 里重新生成代码不会丢失。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "dht11.h"
#include "oled.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---------- 1. MQTT 主题（改主题只改这三行） ---------- */
#define TOPIC_TEMP      "home/temp"     /* 上行：温湿度 */
#define TOPIC_LED       "home/led"      /* 下行：控制指令 */
#define TOPIC_STATE     "home/state"    /* 上行：灯状态 */

/* ---------- 2. 继电器（单路 3.3V，高电平触发） ----------
 * 如果是低电平触发，把 SET / RESET 对调即可 */
#define RELAY_ON()      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET)
#define RELAY_OFF()     HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET)

/* ---------- 3. 串口接收缓冲 ---------- */
#define ESP_RX_SIZE     512

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* ---------- 接收用的环形缓冲（中断写 head，主程序读 tail） ---------- */
uint8_t           esp_rx_buf[ESP_RX_SIZE];
volatile uint16_t esp_rx_head = 0;
volatile uint16_t esp_rx_tail = 0;
uint8_t           esp_rx_byte;

/* ---------- 业务状态 ---------- */
uint8_t  led_state = 0;         /* 0 = 灭，1 = 亮 */
uint8_t  state_dirty = 0;       /* 1 = 状态变了，待上报 */

/* ---------- 连接与保活 ---------- */
uint32_t last_ok_pub = 0;       /* 上次成功发布的时刻（ms） */
uint8_t  need_reconnect = 0;    /* 1 = 需要重连 */
uint8_t  fail_count = 0;        /* 连续发送失败次数 */

/* ---------- 固定报文（长度都已按内容算好，改内容要重算） ---------- */
/* CONNECT：ClientID = "stm32home"，Keep Alive = 60s */
static uint8_t mqtt_connect[] = {
    0x10, 0x15,                                     /* CONNECT，剩余 21 字节 */
    0x00, 0x04, 'M', 'Q', 'T', 'T',                 /* 协议名 "MQTT" */
    0x04,                                           /* 协议级别 4（3.1.1） */
    0x02,                                           /* 连接标志：Clean Session */
    0x00, 0x3C,                                     /* Keep Alive = 60s */
    0x00, 0x09, 's','t','m','3','2','h','o','m','e' /* ClientID */
};

/* SUBSCRIBE：订阅 home/led（8 字节主题），QoS 0
 * 剩余长度 = 2(PacketID) + 2(长度字段) + 8(主题) + 1(QoS) = 13 = 0x0D */
static uint8_t mqtt_sub[] = {
    0x82, 0x0D,                                     /* SUBSCRIBE，剩余 13 字节 */
    0x00, 0x01,                                     /* Packet ID = 1 */
    0x00, 0x08, 'h','o','m','e','/','l','e','d',    /* 主题 */
    0x00                                            /* 请求 QoS 0 */
};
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

/* ==========================================================================
 * 一、串口重定向：让 printf 输出到 USART1（调试口）
 * ========================================================================== */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
}

/* ==========================================================================
 * 二、接收层：USART2 中断 + 环形缓冲
 *   中断只往 head 写，主程序只动 tail，两者互不干扰
 * ========================================================================== */

/* 接收完成回调：存一个字节，然后重新开启接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint16_t next = (esp_rx_head + 1) % ESP_RX_SIZE;

        if (next != esp_rx_tail)                    /* 缓冲区没满才写 */
        {
            esp_rx_buf[esp_rx_head] = esp_rx_byte;
            esp_rx_head = next;
        }

        HAL_UART_Receive_IT(&huart2, &esp_rx_byte, 1);   /* 重新装弹 */
    }
}

/* 把缓冲区里的字节搬到 USART1 打印，攒够 64 字节一次发 */
static void ESP_Pump(void)
{
    uint8_t  tmp[64];
    uint16_t n = 0;

    while (esp_rx_tail != esp_rx_head && n < sizeof(tmp))
    {
        tmp[n++] = esp_rx_buf[esp_rx_tail];
        esp_rx_tail = (esp_rx_tail + 1) % ESP_RX_SIZE;
    }

    if (n > 0)
    {
        HAL_UART_Transmit(&huart1, tmp, n, 100);
    }
}

/* 在 ms 毫秒内持续搬运并打印 */
static void ESP_ShowFor(uint32_t ms)
{
    uint32_t start = HAL_GetTick();

    while (HAL_GetTick() - start < ms)
    {
        ESP_Pump();
    }
}

/* ==========================================================================
 * 三、发送层：AT 指令 + MQTT 原始报文
 * ========================================================================== */

/* --------------------------------------------------------------------------
 * 发送一段原始字节（MQTT 报文）
 * 流程：AT+CIPSEND=<长度> → 等模块回 '>' → 再发字节
 * 返回：0 = 成功，1 = 没等到 '>'（此时不发，避免数据错位）
 * -------------------------------------------------------------------------- */
static uint8_t ESP_SendRaw(uint8_t *data, uint16_t len)
{
    char     cmd[32];
    uint32_t start;
    uint8_t  found = 0;
    uint16_t idx;

    /* ① 先告诉模块"我要发 len 个字节" */
    sprintf(cmd, "AT+CIPSEND=%d\r\n", len);
    HAL_UART_Transmit(&huart2, (uint8_t *)cmd, strlen(cmd), 100);

    /* ② 等 '>'：只扫描不消费，避免把收到的指令读走丢掉 */
    start = HAL_GetTick();
    while (HAL_GetTick() - start < 2000)
    {
        idx = esp_rx_tail;
        while (idx != esp_rx_head)
        {
            if (esp_rx_buf[idx] == '>')
            {
                esp_rx_tail = (idx + 1) % ESP_RX_SIZE;   /* 只把 tail 移过 '>' */
                found = 1;
                break;
            }
            idx = (idx + 1) % ESP_RX_SIZE;
        }

        if (found) break;
    }

    /* ③ 没等到提示符就不发，否则数据会被当成 AT 指令解析 */
    if (!found) return 1;

    /* ④ 真正发出报文 */
    HAL_UART_Transmit(&huart2, data, len, 500);
    return 0;
}

/* 发一条 AT 指令，并等 wait_ms 毫秒把回复打印出来 */
static void ESP_SendAndShow(char *cmd, uint32_t wait_ms)
{
    uint32_t start = HAL_GetTick();

    esp_rx_tail = esp_rx_head;              /* 丢掉上一条的残留 */

    printf("\r\n>>> %s", cmd);
    HAL_UART_Transmit(&huart2, (uint8_t *)cmd, strlen(cmd), 100);

    while (HAL_GetTick() - start < wait_ms)
    {
        ESP_Pump();
    }

    printf("\r\n");
}

/* ==========================================================================
 * 四、MQTT 上行：发布与心跳
 * ========================================================================== */

/* 通用发布：往任意主题发一段文本
 * 剩余长度 = 2(主题长度字段) + 主题长度 + 内容长度，全部自动算 */
static void ESP_Publish(char *topic, char *payload)
{
    uint8_t  pkt[96];
    uint16_t i = 0;
    uint8_t  tlen = strlen(topic);
    uint8_t  plen = strlen(payload);

    pkt[i++] = 0x30;                    /* PUBLISH，QoS 0 */
    pkt[i++] = 2 + tlen + plen;         /* 剩余长度 */
    pkt[i++] = 0x00;                    /* 主题长度高字节 */
    pkt[i++] = tlen;                    /* 主题长度低字节 */
    memcpy(&pkt[i], topic,   tlen); i += tlen;
    memcpy(&pkt[i], payload, plen); i += plen;

    if (ESP_SendRaw(pkt, i) != 0)
    {
        /* 连续 3 次发不出去，判定链路已死 */
        if (++fail_count >= 3)
        {
            need_reconnect = 1;
            fail_count = 0;
        }
    }
    else
    {
        fail_count = 0;
        last_ok_pub = HAL_GetTick();    /* 记录"我还活着" */
    }
}

/* 发温湿度，内容格式 "T=26 H=58" */
static void ESP_PublishTemp(uint8_t t, uint8_t h)
{
    char payload[16];

    sprintf(payload, "T=%d H=%d", t, h);
    ESP_Publish(TOPIC_TEMP, payload);
}

/* 发灯状态，内容格式 "LED=1" / "LED=0" */
static void ESP_PublishState(void)
{
    ESP_Publish(TOPIC_STATE, led_state ? "LED=1" : "LED=0");
}

/* 心跳 PINGREQ：2 字节，告诉服务器"我还活着" */
static void ESP_Ping(void)
{
    uint8_t ping[2] = {0xC0, 0x00};

    ESP_SendRaw(ping, 2);
}

/* ==========================================================================
 * 五、MQTT 下行：解析服务器指令
 *   简化实现：把收到的字节攒成一行文本，找 "home/led1" / "home/led0"
 * ========================================================================== */
static void ESP_Listen(void)
{
    static char    line[32];
    static uint8_t li = 0;
    uint8_t c;

    while (esp_rx_tail != esp_rx_head)
    {
        c = esp_rx_buf[esp_rx_tail];
        esp_rx_tail = (esp_rx_tail + 1) % ESP_RX_SIZE;

        /* 换行 = 一条文本结束，清空，避免 AT 回显和指令攒在一起 */
        if (c == '\r' || c == '\n')
        {
            li = 0;
            continue;
        }

        /* 跳过控制字符（0x00、0x08、0x0B、0xD0 等）
         * 注意：0x00 会截断 C 字符串，必须过滤 */
        if (c < 0x20 || c > 0x7E) continue;

        if (li >= sizeof(line) - 1) li = 0;
        line[li++] = c;
        line[li] = '\0';

        /* ---- 断线检测：模块主动报的三种情况 ---- */
        if (strstr(line, "CLOSED") ||
            strstr(line, "WIFI DISCONNECT") ||
            strstr(line, "SEND FAIL"))
        {
            need_reconnect = 1;
        }

        /* ---- 开灯指令 ---- */
        if (strstr(line, TOPIC_LED "1"))
        {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);  /* 板载 LED 亮 */
            RELAY_ON();
            led_state = 1;
            printf("\r\n[CMD] LED ON\r\n");
            state_dirty = 1;            /* 交给主循环上报，解析中不发送 */
            li = 0;
        }
        /* ---- 关灯指令 ---- */
        else if (strstr(line, TOPIC_LED "0"))
        {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);    /* 板载 LED 灭 */
            RELAY_OFF();
            led_state = 0;
            printf("\r\n[CMD] LED OFF\r\n");
            state_dirty = 1;
            li = 0;
        }
    }
}

/* ==========================================================================
 * 六、连接流程：开机调一次，断线后由主循环再调
 * ========================================================================== */
static void ESP_ConnectAll(void)
{
    esp_rx_tail = esp_rx_head;              /* 丢掉上一轮的残留（CLOSED 等） */

    printf("\r\n===== 连接中 =====\r\n");

    /* ---- 1. WiFi ---- */
    ESP_SendAndShow("AT\r\n", 1000);                                    /* 探活 */
    ESP_SendAndShow("AT+CWMODE=1\r\n", 2000);                           /* Station 模式 */
    ESP_SendAndShow("AT+CWJAP=\"123\",\"88888888\"\r\n", 20000);        /* 改这里：热点名/密码 */
    ESP_SendAndShow("AT+CIFSR\r\n", 3000);                              /* 看是否拿到 IP */

    /* ---- 2. TCP ---- */
    ESP_SendAndShow("AT+CIPCLOSE\r\n", 1000);                           /* 清掉旧 socket */
    ESP_SendAndShow("AT+CIPSTART=\"TCP\",\"broker.hivemq.com\",1883\r\n", 10000);  /* 改这里：服务器 */

    /* ---- 3. MQTT 登录 ---- */
    HAL_Delay(200);
    if (ESP_SendRaw(mqtt_connect, sizeof(mqtt_connect)) != 0)
    {
        printf("\r\n[ERR] CONNECT 发送失败\r\n");
        last_ok_pub = HAL_GetTick();        /* 失败也刷新，形成 30s 退避 */
        return;
    }
    ESP_ShowFor(1000);                      /* 等 CONNACK */

    /* ---- 4. 订阅指令主题 ---- */
    HAL_Delay(300);
    if (ESP_SendRaw(mqtt_sub, sizeof(mqtt_sub)) != 0)
    {
        printf("\r\n[ERR] SUBSCRIBE 发送失败\r\n");
        return;
    }
    ESP_ShowFor(1000);                      /* 等 SUBACK */

    /* ---- 5. 上报一次当前状态 ---- */
    HAL_Delay(200);
    ESP_PublishState();
    last_ok_pub = HAL_GetTick();

    printf("\r\n===== 连接完成 =====\r\n");
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
    /* ---- 传感器数据 ---- */
    uint8_t  dht_t  = 0;
    uint8_t  dht_h  = 0;
    uint8_t  dht_ret = 0;

    /* ---- 各任务的计时起点 ---- */
    uint32_t last_pub  = 0;         /* 上次上报温湿度 */
    uint32_t last_ping = 0;         /* 上次发心跳 */
    uint32_t last_oled = 0;         /* 上次刷屏 */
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
    /* ---- 1. 先把"接收"打开（必须在 USER CODE 里，否则重新生成会丢） ---- */
    HAL_UART_Receive_IT(&huart2, &esp_rx_byte, 1);

    /* ---- 2. 外设初始化 ---- */
    RELAY_OFF();                                                /* 继电器先松开 */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);        /* 板载 LED 先灭 */
    led_state = 0;

    DHT11_Init();
    OLED_Init();
    OLED_Clear();

    /* ---- 3. 连 WiFi / TCP / MQTT ---- */
    ESP_ConnectAll();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        /* ---- 0. 看门狗：30 秒没成功发出去，说明链路已死 ---- */
        if (!need_reconnect && (HAL_GetTick() - last_ok_pub > 30000))
        {
            printf("\r\n[WATCHDOG] 30 秒无成功发送，强制重连\r\n");
            need_reconnect = 1;
        }

        /* ---- 1. 需要重连时，走一遍完整连接流程 ---- */
        if (need_reconnect)
        {
            need_reconnect = 0;
            printf("\r\n[RECONNECT] 检测到断开，3 秒后重连...\r\n");
            HAL_Delay(3000);
            ESP_ConnectAll();

            last_pub  = HAL_GetTick();      /* 重连后重置节拍 */
            last_ping = HAL_GetTick();
        }

        /* ---- 2. 每 5 秒：读传感器 + 上报 ---- */
        if (HAL_GetTick() - last_pub > 5000)
        {
            last_pub = HAL_GetTick();

            if (DHT11_Read(&dht_t, &dht_h) == 0)        /* 读失败就不发，避免假数据 */
            {
                ESP_PublishTemp(dht_t, dht_h);
            }
        }

        /* ---- 3. 每 30 秒：心跳 + 同步一次状态 ---- */
        if (HAL_GetTick() - last_ping > 30000)
        {
            last_ping = HAL_GetTick();
            ESP_Ping();
            ESP_PublishState();
        }

        /* ---- 4. 每 1 秒：刷新屏幕 ---- */
        if (HAL_GetTick() - last_oled > 1000)
        {
            char buf[24];

            last_oled = HAL_GetTick();

            printf("[OLED] led_state=%d\r\n", led_state);

            /* 第 1 行：温湿度 */
            sprintf(buf, "T=%dC H=%d%%", dht_t, dht_h);
            OLED_ShowString(0, 0, buf, 16);

            /* 第 2 行：网络状态（15 秒内发成功过就算 OK） */
            OLED_ShowString(0, 2,
                    (HAL_GetTick() - last_ok_pub < 15000) ? "NET OK  " : "NET LOST", 16);

            /* 第 3 行：灯状态 */
            OLED_ShowString(0, 4,
                    led_state ? "LED ON  " : "LED OFF ", 16);
        }

        /* ---- 5. 处理收到的数据（指令、断线提示） ---- */
        ESP_Listen();

        /* ---- 6. 状态变了就上报（不在解析里发，避免冲突） ---- */
        if (state_dirty)
        {
            state_dirty = 0;
            ESP_PublishState();
        }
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
  huart2.Init.BaudRate = 115200;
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
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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
