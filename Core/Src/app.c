#include "app.h"
#include "main.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * F401CCU6 single-axis bus-servo demo (task 3, gimbal angle control).
 *
 * Wiring:
 *   PC USB-TTL  -> USART1: PA9=TX, PA10=RX, GND, 3.3V TTL, 115200 8N1
 *   ZLink TTL   -> USART2: PA2=TX, PA3=RX, GND, jumper = TTL<->ZX (function 2)
 *   ST-Link V2  -> SWD: PA13=SWDIO, PA14=SWCLK, 3.3V, GND
 *   Servo 000   -> ZLink bus port, power from 8.4V module (NOT 3.3V)
 *
 * The blank project runs from HSI 16 MHz. 115200 baud is within tolerance.
 * No servo command is sent at boot; movement only happens after a PC command.
 */

#define SERVO_ID            0U
#define SERVO_P_MIN         500U
#define SERVO_P_MAX         2500U
#define SERVO_P_CENTER      1500U
#define SERVO_T_MIN         1U
#define SERVO_T_MAX         9999U
#define DEFAULT_TIME_MS     1000U

#define PC_LINE_MAX         128U
#define BUS_LINE_MAX        96U

static UART_HandleTypeDef s_pc_uart;   /* USART1: PC USB-TTL */
static UART_HandleTypeDef s_bus_uart;  /* USART2: ZLink TTL  */

static char s_pc_line[PC_LINE_MAX];
static uint16_t s_pc_len;
static char s_bus_line[BUS_LINE_MAX];
static uint16_t s_bus_len;

static uint16_t s_current_p = SERVO_P_CENTER;
static uint16_t s_default_t = DEFAULT_TIME_MS;

static void pc_write(const char *s)
{
  HAL_UART_Transmit(&s_pc_uart, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

static void pc_printf(const char *fmt, ...)
{
  char buf[256];
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0)
  {
    return;
  }
  if ((size_t)n >= sizeof(buf))
  {
    n = (int)sizeof(buf) - 1;
  }
  HAL_UART_Transmit(&s_pc_uart, (uint8_t *)buf, (uint16_t)n, 200);
}

static void bus_write(const char *s)
{
  HAL_UART_Transmit(&s_bus_uart, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

static uint16_t abs_delta(uint16_t a, uint16_t b)
{
  return (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

static uint16_t suggest_time_ms(uint16_t target_p)
{
  uint32_t t = 500U + (uint32_t)abs_delta(target_p, s_current_p) * 3U;
  if (t < 400U)
  {
    t = 400U;
  }
  if (t > 3000U)
  {
    t = 3000U;
  }
  return (uint16_t)t;
}

static void send_position(uint16_t p, uint16_t t_ms)
{
  char cmd[32];

  if (p < SERVO_P_MIN)
  {
    p = SERVO_P_MIN;
  }
  if (p > SERVO_P_MAX)
  {
    p = SERVO_P_MAX;
  }
  if (t_ms < SERVO_T_MIN)
  {
    t_ms = SERVO_T_MIN;
  }
  if (t_ms > SERVO_T_MAX)
  {
    t_ms = SERVO_T_MAX;
  }

  (void)snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!", SERVO_ID, p, t_ms);
  pc_printf("TX %s\r\n", cmd);
  s_bus_len = 0U;
  bus_write(cmd);
  s_current_p = p;
}

static void send_query(const char *suffix)
{
  char cmd[24];

  (void)snprintf(cmd, sizeof(cmd), "#%03u%s!", SERVO_ID, suffix);
  pc_printf("TX %s\r\n", cmd);
  s_bus_len = 0U;
  bus_write(cmd);
}

static void send_stop_all(void)
{
  pc_printf("TX #255PDST!\r\n");
  s_bus_len = 0U;
  bus_write("#255PDST!");
}

static void print_help(void)
{
  pc_write("\r\nRobomini F401 task-3 single-axis bus-servo demo\r\n");
  pc_write("Servo ID: 000 (ZLink USART2), P range 500..2500, center 1500\r\n");
  pc_write("Commands:\r\n");
  pc_write("  HELP / ?                 this text\r\n");
  pc_write("  STATUS                   current state\r\n");
  pc_write("  CENTER / HOME            P=1500, default T\r\n");
  pc_write("  MOVE <P> [T]             e.g. MOVE 1500 1000\r\n");
  pc_write("  P <P> [T]                alias of MOVE\r\n");
  pc_write("  ANGLE <deg> [T]          offset from center, -135..+135\r\n");
  pc_write("  T <ms>                   set default T, 1..9999\r\n");
  pc_write("  STOP                     broadcast #255PDST!\r\n");
  pc_write("  VER / PID / PRAD / PMOD  query servo\r\n");
  pc_write("  Raw line #... or {...}   forwarded to ZLink\r\n");
  pc_write("  LIMIT                    show software limits\r\n");
}

static int parse_u16(const char *s, uint16_t *out)
{
  char *end;
  long v;

  if (s == NULL || *s == '\0')
  {
    return 0;
  }
  v = strtol(s, &end, 10);
  if (end == s || *end != '\0' || v < 0 || v > 65535L)
  {
    return 0;
  }
  *out = (uint16_t)v;
  return 1;
}

static void handle_line(char *line)
{
  char *cmd;
  char *arg1;
  char *arg2;
  char *cmd_upper;
  size_t i;

  if (line[0] == '\0')
  {
    return;
  }

  /* Raw passthrough is useful for checking the ZLink/servo link. */
  if (line[0] == '#' || line[0] == '{' || line[0] == '$')
  {
    bus_write(line);
    pc_printf("TX %s\r\n", line);
    return;
  }

  cmd = strtok(line, " \t");
  if (cmd == NULL)
  {
    return;
  }
  arg1 = strtok(NULL, " \t");
  arg2 = strtok(NULL, " \t");

  for (i = 0; cmd[i] != '\0'; ++i)
  {
    if (cmd[i] >= 'a' && cmd[i] <= 'z')
    {
      cmd[i] = (char)(cmd[i] - 'a' + 'A');
    }
  }
  cmd_upper = cmd;

  if (strcmp(cmd_upper, "HELP") == 0 || strcmp(cmd_upper, "?") == 0)
  {
    print_help();
  }
  else if (strcmp(cmd_upper, "STATUS") == 0)
  {
    pc_printf("ID=000 P=%04u T=%04u (last commanded; query PRAD for actual)\r\n",
              s_current_p, s_default_t);
  }
  else if (strcmp(cmd_upper, "CENTER") == 0 || strcmp(cmd_upper, "HOME") == 0)
  {
    send_position(SERVO_P_CENTER, s_default_t);
  }
  else if (strcmp(cmd_upper, "MOVE") == 0 || strcmp(cmd_upper, "P") == 0)
  {
    uint16_t p;
    uint16_t t;
    if (!parse_u16(arg1, &p))
    {
      pc_write("ERR usage: MOVE <P> [T]\r\n");
      return;
    }
    if (p < SERVO_P_MIN || p > SERVO_P_MAX)
    {
      pc_printf("ERR P must be %u..%u\r\n", SERVO_P_MIN, SERVO_P_MAX);
      return;
    }
    if (arg2 != NULL && !parse_u16(arg2, &t))
    {
      pc_write("ERR T must be an integer\r\n");
      return;
    }
    else if (arg2 == NULL)
    {
      t = suggest_time_ms(p);
    }
    if (t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR T must be %u..%u ms\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    send_position(p, t);
  }
  else if (strcmp(cmd_upper, "ANGLE") == 0)
  {
    char *end;
    float deg;
    uint16_t p;
    uint16_t t;

    if (arg1 == NULL)
    {
      pc_write("ERR usage: ANGLE <deg> [T]\r\n");
      return;
    }
    deg = strtof(arg1, &end);
    if (end == arg1 || *end != '\0')
    {
      pc_write("ERR ANGLE must be a number\r\n");
      return;
    }
    if (deg < -135.0f)
    {
      deg = -135.0f;
    }
    if (deg > 135.0f)
    {
      deg = 135.0f;
    }
    p = (uint16_t)(1500.0f + deg * (2000.0f / 270.0f) + (deg >= 0.0f ? 0.5f : -0.5f));
    if (p < SERVO_P_MIN)
    {
      p = SERVO_P_MIN;
    }
    if (p > SERVO_P_MAX)
    {
      p = SERVO_P_MAX;
    }
    if (arg2 != NULL)
    {
      if (!parse_u16(arg2, &t))
      {
        pc_write("ERR T must be an integer\r\n");
        return;
      }
    }
    else
    {
      t = suggest_time_ms(p);
    }
    if (t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR T must be %u..%u ms\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    send_position(p, t);
  }
  else if (strcmp(cmd_upper, "T") == 0)
  {
    uint16_t t;
    if (!parse_u16(arg1, &t) || t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR usage: T %u..%u\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    s_default_t = t;
    pc_printf("OK default T=%04u ms\r\n", s_default_t);
  }
  else if (strcmp(cmd_upper, "STOP") == 0)
  {
    send_stop_all();
  }
  else if (strcmp(cmd_upper, "VER") == 0)
  {
    send_query("PVER");
  }
  else if (strcmp(cmd_upper, "PID") == 0)
  {
    send_query("PID");
  }
  else if (strcmp(cmd_upper, "PRAD") == 0)
  {
    send_query("PRAD");
  }
  else if (strcmp(cmd_upper, "PMOD") == 0)
  {
    send_query("PMOD");
  }
  else if (strcmp(cmd_upper, "LIMIT") == 0)
  {
    pc_printf("P=%u..%u center=%u T=%u..%u ms\r\n",
              SERVO_P_MIN, SERVO_P_MAX, SERVO_P_CENTER,
              SERVO_T_MIN, SERVO_T_MAX);
  }
  else
  {
    pc_write("ERR unknown command; type HELP\r\n");
  }
}

static void poll_pc(void)
{
  while (__HAL_UART_GET_FLAG(&s_pc_uart, UART_FLAG_RXNE) != RESET)
  {
    uint8_t c = (uint8_t)(s_pc_uart.Instance->DR & 0xFFU);
    if (c == '\r' || c == '\n')
    {
      if (s_pc_len > 0U)
      {
        s_pc_line[s_pc_len] = '\0';
        handle_line(s_pc_line);
        s_pc_len = 0U;
      }
      continue;
    }
    if (c == '\b' || c == 0x7FU)
    {
      if (s_pc_len > 0U)
      {
        --s_pc_len;
      }
      continue;
    }
    if (s_pc_len < (PC_LINE_MAX - 1U))
    {
      s_pc_line[s_pc_len++] = (char)c;
    }
    else
    {
      s_pc_len = 0U;
      pc_write("ERR line too long\r\n");
    }
  }
}

static void poll_bus(void)
{
  while (__HAL_UART_GET_FLAG(&s_bus_uart, UART_FLAG_RXNE) != RESET)
  {
    uint8_t c = (uint8_t)(s_bus_uart.Instance->DR & 0xFFU);
    if (c == '\r' || c == '\n')
    {
      /* 忽略帧内/帧尾 CRLF，避免把一帧拆成两条 RX */
      continue;
    }
    if (c == '!')
    {
      if (s_bus_len > 0U)
      {
        s_bus_line[s_bus_len] = '\0';
        pc_printf("RX %s!\r\n", s_bus_line);
        s_bus_len = 0U;
      }
      continue;
    }
    if (s_bus_len < (BUS_LINE_MAX - 1U))
    {
      s_bus_line[s_bus_len++] = (char)c;
    }
    else
    {
      s_bus_len = 0U;
    }
  }
}

static void uart_init_one(UART_HandleTypeDef *h, USART_TypeDef *inst)
{
  h->Instance = inst;
  h->Init.BaudRate = 115200;
  h->Init.WordLength = UART_WORDLENGTH_8B;
  h->Init.StopBits = UART_STOPBITS_1;
  h->Init.Parity = UART_PARITY_NONE;
  h->Init.Mode = UART_MODE_TX_RX;
  h->Init.HwFlowCtl = UART_HWCONTROL_NONE;
  h->Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(h) != HAL_OK)
  {
    Error_Handler();
  }
}

void App_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE();

  /* PA9/PA10 = USART1 TX/RX, AF7 */
  gpio.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* PA2/PA3 = USART2 TX/RX, AF7 */
  gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  gpio.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &gpio);

  uart_init_one(&s_pc_uart, USART1);
  uart_init_one(&s_bus_uart, USART2);

  s_pc_len = 0U;
  s_bus_len = 0U;
  s_current_p = SERVO_P_CENTER;
  s_default_t = DEFAULT_TIME_MS;

  pc_write("\r\nRobomini ready: F401 task-3 bus-servo, type HELP\r\n");
}

void App_Loop(void)
{
  poll_pc();
  poll_bus();
}
