# STM32 物联网环境监测与远程控制系统

基于 **STM32F103C8T6 + ESP8266** 的温湿度监测与远程控制终端。

采集 DHT11 温湿度 → 通过 **手写 MQTT 3.1.1 报文** 上报到 MQTT Broker → 手机/电脑端实时查看，并可下发指令控制继电器与板载 LED。OLED 本地显示数据与网络状态，具备**三层断线检测与自动重连**能力。

> 起因：手上的 ESP8266-01S 是 2016 年的 AT 1.3.0 固件，**不支持任何 MQTT AT 指令**，也不足以刷入新版 ESP-AT。于是按协议规范自己拼报文，反而把 MQTT 从头到尾摸了一遍。

---

## 功能特性

- **温湿度采集**：DHT11，单总线时序，5 秒一次
- **MQTT 上行**：手写 CONNECT / PUBLISH / SUBSCRIBE / PINGREQ
- **MQTT 下行**：订阅控制主题，解析指令控制继电器
- **状态回传**：执行后立即上报当前状态，网页可见真实状态
- **断线重连**：CLOSED / SEND FAIL / 30 秒看门狗，三层检测 + 自动重连
- **本地显示**：0.96" OLED（SSD1306，软件 I2C），显示温湿度、网络、灯状态
- **心跳保活**：Keep Alive 60s，30s 发一次 PINGREQ

---

## 硬件

| 模块 | 型号 | 说明 |
|---|---|---|
| 主控 | STM32F103C8T6 | 72MHz，64KB Flash / 20KB RAM |
| 温湿度 | DHT11 | 4 针裸片需 4.7k 上拉 |
| 显示 | 0.96" OLED SSD1306 | I2C，本工程用软件模拟 |
| WiFi | ESP8266-01S | AT 固件 1.3.0 |
| 稳压 | AMS1117-3.3 | 给 ESP8266 独立供电，配 470uF |
| 执行器 | 单路继电器 3.3V | 高电平触发 |
| 调试 | USB-TTL（CH340） | 看串口日志 |

### 接线

| 外设 | 引脚 | 说明 |
|---|---|---|
| DHT11 DATA | **PA1** | 4.7k 上拉到 3.3V |
| OLED SCL | **PB1** | 软件模拟 I2C |
| OLED SDA | **PB0** | |
| 继电器 IN | **PB5** | 高电平吸合 |
| ESP8266 TX | **PA3** | USART2_RX |
| ESP8266 RX | **PA2** | USART2_TX |
| 调试 TX | **PA9** | USART1，115200 |
| 调试 RX | **PA10** | |
| 板载 LED | PC13 | 低电平点亮 |

> ⚠️ ESP8266 峰值电流 300mA+，**务必用 AMS1117 独立供电**，不要从最小系统板的 3.3V 取电。

---

## 系统架构

```
        ┌──────────┐  单总线   ┌──────────────┐  USART2   ┌──────────┐
        │  DHT11   │─────────►│              │◄─────────►│ ESP8266  │
        └──────────┘          │ STM32F103C8T6│   AT 指令  │  -01S    │
        ┌──────────┐  软件I2C  │              │           └────┬─────┘
        │  OLED    │◄─────────│              │                │ WiFi
        └──────────┘          │              │                ▼
        ┌──────────┐   GPIO    │              │           ┌──────────┐
        │  继电器   │◄─────────│              │           │  Broker  │
        └──────────┘          └──────────────┘           └────┬─────┘
                                    ▲                         │
                                    └─────────────────────────┘
                                        MQTT（手写报文）
```

软件分层：

```
应用层    业务逻辑（采集/上报/控制/显示）
协议层    MQTT 报文拼装与解析（手写）
传输层    AT 指令 + TCP（ESP8266 内部实现）
驱动层    DHT11 / OLED / GPIO / USART
```

---

## MQTT 主题设计

| 主题 | 方向 | 内容 | 说明 |
|---|---|---|---|
| `home/temp` | 上行 | `T=25 H=58` | 温湿度，5 秒一条 |
| `home/state` | 上行 | `LED=1` / `LED=0` | 执行后回传真实状态 |
| `home/led` | 下行 | `1` / `0` | 控制继电器与 LED |

连接参数（`Core/Src/main.c` 里的 `ESP_ConnectAll`）：

```c
ESP_SendAndShow("AT+CWJAP=\"你的WiFi名\",\"你的密码\"\r\n", 20000);
ESP_SendAndShow("AT+CIPSTART=\"TCP\",\"broker.hivemq.com\",1883\r\n", 10000);
```

---

## 关键技术点

### 1. 手写 MQTT 报文

AT 固件不支持 MQTT，全部报文手动拼装：

```c
/* CONNECT：ClientID = "stm32home"，Keep Alive = 60s */
static uint8_t mqtt_connect[] = {
    0x10, 0x15,                                     /* CONNECT，剩余 21 字节 */
    0x00, 0x04, 'M', 'Q', 'T', 'T',                 /* 协议名 */
    0x04,                                           /* 协议级别 4（3.1.1） */
    0x02,                                           /* 连接标志：Clean Session */
    0x00, 0x3C,                                     /* Keep Alive */
    0x00, 0x09, 's','t','m','3','2','h','o','m','e' /* ClientID */
};
```

PUBLISH 的剩余长度用 `strlen` 动态计算，改主题不会算错。

### 2. 中断接收 + 环形缓冲

串口接收走中断，数据进环形缓冲；主循环慢慢取。`head` 只由中断推进，`tail` 只由主循环推进，**互不干扰、不清零**。

```c
uint16_t next = (esp_rx_head + 1) % ESP_RX_SIZE;
if (next != esp_rx_tail)          /* 留一格，用于区分满/空 */
{
    esp_rx_buf[esp_rx_head] = esp_rx_byte;
    esp_rx_head = next;
}
```

### 3. 两段式发送

`AT+CIPSEND=<n>` 之后必须等模块回 `>` 才能发数据；等的时候**只扫描不消费**，否则会把收到的指令一起吃掉。

### 4. 三层断线检测

| 信号 | 来源 |
|---|---|
| `CLOSED` / `WIFI DISCONNECT` | 模块主动上报 |
| `SEND FAIL` | TCP 半死（收得下、发不出） |
| 30 秒无成功发布 | 看门狗兜底 |

---

## 快速开始

1. **生成工程**：用 STM32CubeMX 打开 `MyHome.ioc`，Toolchain 选 `MDK-ARM V5`，生成代码
2. **改配置**：在 `Core/Src/main.c` 的 `ESP_ConnectAll()` 里改 WiFi 名称/密码、Broker 地址
3. **编译**：Keil MDK 打开 `MDK-ARM/MyHome.uvprojx`，`F7` 编译
4. **下载**：ST-Link，`F8` 下载，勾 `Reset and Run`
5. **看日志**：USB-TTL 接 PA9/PA10，115200，应看到 `===== 连接完成 =====`
6. **验证**：MQTT 客户端连同一个 Broker，订阅 `home/temp` 看数据，向 `home/led` 发 `1` 控制继电器

> Keil 需勾选 `Use MicroLIB`，否则 `printf` 重定向无效。

---

## 踩坑记录

| 现象 | 根因 | 解决 |
|---|---|---|
| 编译成功但程序不跑 | CubeMX 重新生成时把 Keil 的 Debug 重置成 Simulator | 改回 ST-Link Debugger + Reset and Run |
| 串口回显“隔一个丢一个” | 主程序打印后清零长度，抹掉中断刚写入的字节 | 改环形缓冲，读写指针各管各的 |
| 灯永远不亮 | 报文里的 `0x00` 把 C 字符串截断，`strstr` 找不到 | 过滤不可打印字符 |
| 指令偶尔失效 | 发送时等 `>` 把接收缓冲的指令读走丢弃 | 只扫描不消费 |
| 换主题后连接被断开 | 剩余长度没跟着改 | 长度用 `strlen` 动态算 |
| 60 秒后掉线 | 没有心跳 | 30 秒发一次 PINGREQ |

---

## 目录结构

```
MyHome/
├── Core/
│   ├── Inc/             # 头文件（main.h、dht11.h、oled.h、oledfont.h…）
│   └── Src/             # main.c、dht11.c、oled.c、stm32f1xx_it.c…
├── Drivers/             # HAL 库与 CMSIS
├── MDK-ARM/             # Keil 工程
├── MyHome.ioc           # CubeMX 工程文件
└── README.md
```

---

## 已知限制

- MQTT 剩余长度只写 1 字节，**payload 超过 127 字节会出错**
- 下行解析是简化实现，只认固定主题与固定内容
- 重连没有指数退避，失败会按固定间隔重试
- 未做本地自治（断网时无法按键控制）

---

## License

MIT
