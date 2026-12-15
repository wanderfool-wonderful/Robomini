#include "app.h"
#include "main.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * F401CCU6 dual-axis bus-servo demo (task 3, gimbal angle control).
 *
 * Wiring:
 *   PC USB-TTL  -> USART1: PA9=TX, PA10=RX, GND, 3.3V TTL, 115200 8N1
 *   ZLink TTL   -> USART2: PA2=TX, PA3=RX, GND, jumper = TTL<->ZX (function 2)
 *   ST-Link V2  -> SWD: PA13=SWDIO, PA14=SWCLK, 3.3V, GND
 *   Servo 000/001 -> ZLink bus port, power from 8.4V module (NOT 3.3V)
 *
 * Axis 000 and 001 share one bus.  A group command with { ... } makes
 * both axes start and finish together with the same T.
 *
 * The blank project runs from HSI 16 MHz. 115200 baud is within tolerance.
 * No servo command is sent at boot; movement only happens after a PC command.
 */

#define AXIS_COUNT          2U
#define SERVO_P_MIN         500U
#define SERVO_P_MAX         2500U
#define SERVO_P_CENTER      1500U
#define SERVO_T_MIN         1U
#define SERVO_T_MAX         9999U
#define DEFAULT_TIME_MS     1000U
#define ANGLE_LIMIT_DEG     135.0f

#define PC_LINE_MAX         128U
#define BUS_LINE_MAX        96U

typedef struct
{
  uint8_t id;
  uint16_t current_p;
} AxisState;

static UART_HandleTypeDef s_pc_uart;   /* USART1: PC USB-TTL */
static UART_HandleTypeDef s_bus_uart;  /* USART2: ZLink TTL  */

static char s_pc_line[PC_LINE_MAX];
static uint16_t s_pc_len;
static char s_bus_line[BUS_LINE_MAX];
static uint16_t s_bus_len;

static AxisState s_axis[AXIS_COUNT] =
{
  { 0U, SERVO_P_CENTER },
  { 1U, SERVO_P_CENTER }
};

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

static uint16_t suggest_time_ms(uint8_t axis, uint16_t target_p)
{
  uint32_t t;

  if (axis >= AXIS_COUNT)
  {
    return DEFAULT_TIME_MS;
  }
  t = 500U + (uint32_t)abs_delta(target_p, s_axis[axis].current_p) * 3U;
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

static void send_position(uint8_t axis, uint16_t p, uint16_t t_ms)
{
  char cmd[32];

  if (axis >= AXIS_COUNT)
  {
    return;
  }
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

  (void)snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!",
                 (unsigned)s_axis[axis].id, (unsigned)p, (unsigned)t_ms);
  pc_printf("TX %s\r\n", cmd);
  s_bus_len = 0U;
  bus_write(cmd);
  s_axis[axis].current_p = p;
}

static void send_sync(uint16_t p0, uint16_t p1, uint16_t t_ms)
{
  char cmd[64];

  if (p0 < SERVO_P_MIN)
  {
    p0 = SERVO_P_MIN;
  }
  if (p0 > SERVO_P_MAX)
  {
    p0 = SERVO_P_MAX;
  }
  if (p1 < SERVO_P_MIN)
  {
    p1 = SERVO_P_MIN;
  }
  if (p1 > SERVO_P_MAX)
  {
    p1 = SERVO_P_MAX;
  }
  if (t_ms < SERVO_T_MIN)
  {
    t_ms = SERVO_T_MIN;
  }
  if (t_ms > SERVO_T_MAX)
  {
    t_ms = SERVO_T_MAX;
  }

  (void)snprintf(cmd, sizeof(cmd),
                 "{#%03uP%04uT%04u!#%03uP%04uT%04u!}",
                 (unsigned)s_axis[0].id, (unsigned)p0, (unsigned)t_ms,
                 (unsigned)s_axis[1].id, (unsigned)p1, (unsigned)t_ms);
  pc_printf("TX %s\r\n", cmd);
  s_bus_len = 0U;
  bus_write(cmd);
  s_axis[0].current_p = p0;
  s_axis[1].current_p = p1;
}

static void send_query(uint8_t axis, const char *suffix)
{
  char cmd[24];

  if (axis >= AXIS_COUNT)
  {
    return;
  }
  (void)snprintf(cmd, sizeof(cmd), "#%03u%s!", (unsigned)s_axis[axis].id, suffix);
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

static uint16_t angle_to_p(float deg)
{
  float p;

  if (deg < -ANGLE_LIMIT_DEG)
  {
    deg = -ANGLE_LIMIT_DEG;
  }
  if (deg > ANGLE_LIMIT_DEG)
  {
    deg = ANGLE_LIMIT_DEG;
  }
  p = 1500.0f + deg * (2000.0f / 270.0f);
  if (p < (float)SERVO_P_MIN)
  {
    p = (float)SERVO_P_MIN;
  }
  if (p > (float)SERVO_P_MAX)
  {
    p = (float)SERVO_P_MAX;
  }
  return (uint16_t)(p + 0.5f);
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

static int parse_axis(const char *s, uint8_t *axis)
{
  uint16_t v;

  if (!parse_u16(s, &v) || v >= AXIS_COUNT)
  {
    return 0;
  }
  *axis = (uint8_t)v;
  return 1;
}

static int parse_angle(const char *s, uint16_t *p)
{
  char *end;
  float deg;

  if (s == NULL || *s == '\0')
  {
    return 0;
  }
  deg = strtof(s, &end);
  if (end == s || *end != '\0')
  {
    return 0;
  }
  *p = angle_to_p(deg);
  return 1;
}

static int split_args(char *line, char *argv[], int max_args)
{
  int argc = 0;
  char *p = line;

  while (*p != '\0' && argc < max_args)
  {
    while (*p == ' ' || *p == '\t')
    {
      ++p;
    }
    if (*p == '\0')
    {
      break;
    }
    argv[argc++] = p;
    while (*p != '\0' && *p != ' ' && *p != '\t')
    {
      ++p;
    }
    if (*p != '\0')
    {
      *p++ = '\0';
    }
  }
  return argc;
}

static void print_help(void)
{
  pc_write("\r\nRobomini F401 task-3 dual-axis bus-servo demo\r\n");
  pc_write("Axes: 000 and 001 on ZLink USART2, P 500..2500, center 1500\r\n");
  pc_write("Commands:\r\n");
  pc_write("  HELP / ?                    this text\r\n");
  pc_write("  STATUS                      last commanded P for both axes\r\n");
  pc_write("  A <P> [T]                   axis 000, e.g. A 1600 1000\r\n");
  pc_write("  B <P> [T]                   axis 001, e.g. B 1400 1000\r\n");
  pc_write("  AANGLE <deg> [T]            axis 000 offset, -135..+135\r\n");
  pc_write("  BANGLE <deg> [T]            axis 001 offset, -135..+135\r\n");
  pc_write("  BOTH <P0> <P1> [T]          sync both axes, same T\r\n");
  pc_write("  BOTHANGLE <deg0> <deg1> [T] sync both axes by angle\r\n");
  pc_write("  CENTER [0|1] / HOME         both center, or one axis\r\n");
  pc_write("  MOVE <P> [T]                legacy: axis 000\r\n");
  pc_write("  ANGLE <deg> [T]             legacy: axis 000\r\n");
  pc_write("  T <ms>                      default T, 1..9999\r\n");
  pc_write("  STOP                        broadcast #255PDST!\r\n");
  pc_write("  VER/PID/PRAD/PMOD [0|1]     query one axis (default 000)\r\n");
  pc_write("  LIMIT [0|1]                 show software limits\r\n");
  pc_write("  Raw #... or {...}           forwarded to ZLink\r\n");
}

static void handle_line(char *line)
{
  char *argv[6];
  char *cmd_upper;
  int argc;
  size_t i;
  uint8_t axis;
  uint16_t p;
  uint16_t p0;
  uint16_t p1;
  uint16_t t;

  if (line[0] == '\0')
  {
    return;
  }

  /* Raw passthrough is useful for checking the ZLink/servo link. */
  if (line[0] == '#' || line[0] == '{' || line[0] == '$')
  {
    pc_printf("TX %s\r\n", line);
    s_bus_len = 0U;
    bus_write(line);
    return;
  }

  argc = split_args(line, argv, (int)(sizeof(argv) / sizeof(argv[0])));
  if (argc == 0)
  {
    return;
  }
  cmd_upper = argv[0];
  for (i = 0; cmd_upper[i] != '\0'; ++i)
  {
    if (cmd_upper[i] >= 'a' && cmd_upper[i] <= 'z')
    {
      cmd_upper[i] = (char)(cmd_upper[i] - 'a' + 'A');
    }
  }

  if (strcmp(cmd_upper, "HELP") == 0 || strcmp(cmd_upper, "?") == 0)
  {
    print_help();
  }
  else if (strcmp(cmd_upper, "STATUS") == 0)
  {
    pc_printf("ID=%03u P=%04u | ID=%03u P=%04u | default T=%04u\r\n",
              (unsigned)s_axis[0].id, (unsigned)s_axis[0].current_p,
              (unsigned)s_axis[1].id, (unsigned)s_axis[1].current_p,
              (unsigned)s_default_t);
  }
  else if (strcmp(cmd_upper, "CENTER") == 0 || strcmp(cmd_upper, "HOME") == 0)
  {
    if (argc >= 2)
    {
      if (!parse_axis(argv[1], &axis))
      {
        pc_write("ERR axis must be 0 or 1\r\n");
        return;
      }
      send_position(axis, SERVO_P_CENTER, s_default_t);
    }
    else
    {
      send_sync(SERVO_P_CENTER, SERVO_P_CENTER, s_default_t);
    }
  }
  else if (strcmp(cmd_upper, "A") == 0 || strcmp(cmd_upper, "B") == 0 ||
           strcmp(cmd_upper, "M0") == 0 || strcmp(cmd_upper, "M1") == 0 ||
           strcmp(cmd_upper, "MOVE") == 0 || strcmp(cmd_upper, "P") == 0)
  {
    if (strcmp(cmd_upper, "B") == 0 || strcmp(cmd_upper, "M1") == 0)
    {
      axis = 1U;
    }
    else
    {
      axis = 0U;
    }
    if (argc < 2 || !parse_u16(argv[1], &p))
    {
      pc_write("ERR usage: A|B <P> [T]\r\n");
      return;
    }
    if (p < SERVO_P_MIN || p > SERVO_P_MAX)
    {
      pc_printf("ERR P must be %u..%u\r\n", SERVO_P_MIN, SERVO_P_MAX);
      return;
    }
    if (argc >= 3)
    {
      if (!parse_u16(argv[2], &t))
      {
        pc_write("ERR T must be an integer\r\n");
        return;
      }
    }
    else
    {
      t = suggest_time_ms(axis, p);
    }
    if (t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR T must be %u..%u ms\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    send_position(axis, p, t);
  }
  else if (strcmp(cmd_upper, "AANGLE") == 0 ||
           strcmp(cmd_upper, "BANGLE") == 0 ||
           strcmp(cmd_upper, "ANGLE") == 0)
  {
    axis = (strcmp(cmd_upper, "BANGLE") == 0) ? 1U : 0U;
    if (argc < 2 || !parse_angle(argv[1], &p))
    {
      pc_write("ERR usage: AANGLE|BANGLE <deg> [T]\r\n");
      return;
    }
    if (argc >= 3)
    {
      if (!parse_u16(argv[2], &t))
      {
        pc_write("ERR T must be an integer\r\n");
        return;
      }
    }
    else
    {
      t = suggest_time_ms(axis, p);
    }
    if (t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR T must be %u..%u ms\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    send_position(axis, p, t);
  }
  else if (strcmp(cmd_upper, "BOTH") == 0 || strcmp(cmd_upper, "SYNC") == 0)
  {
    if (argc < 3 || !parse_u16(argv[1], &p0) || !parse_u16(argv[2], &p1))
    {
      pc_write("ERR usage: BOTH <P0> <P1> [T]\r\n");
      return;
    }
    if (p0 < SERVO_P_MIN || p0 > SERVO_P_MAX ||
        p1 < SERVO_P_MIN || p1 > SERVO_P_MAX)
    {
      pc_printf("ERR P must be %u..%u\r\n", SERVO_P_MIN, SERVO_P_MAX);
      return;
    }
    if (argc >= 4)
    {
      if (!parse_u16(argv[3], &t))
      {
        pc_write("ERR T must be an integer\r\n");
        return;
      }
    }
    else
    {
      uint16_t t0 = suggest_time_ms(0U, p0);
      uint16_t t1 = suggest_time_ms(1U, p1);
      t = (t0 >= t1) ? t0 : t1;
    }
    if (t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR T must be %u..%u ms\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    send_sync(p0, p1, t);
  }
  else if (strcmp(cmd_upper, "BOTHANGLE") == 0 ||
           strcmp(cmd_upper, "SYNCANGLE") == 0)
  {
    if (argc < 3 || !parse_angle(argv[1], &p0) || !parse_angle(argv[2], &p1))
    {
      pc_write("ERR usage: BOTHANGLE <deg0> <deg1> [T]\r\n");
      return;
    }
    if (argc >= 4)
    {
      if (!parse_u16(argv[3], &t))
      {
        pc_write("ERR T must be an integer\r\n");
        return;
      }
    }
    else
    {
      uint16_t t0 = suggest_time_ms(0U, p0);
      uint16_t t1 = suggest_time_ms(1U, p1);
      t = (t0 >= t1) ? t0 : t1;
    }
    if (t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR T must be %u..%u ms\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    send_sync(p0, p1, t);
  }
  else if (strcmp(cmd_upper, "T") == 0)
  {
    if (argc < 2 || !parse_u16(argv[1], &t) ||
        t < SERVO_T_MIN || t > SERVO_T_MAX)
    {
      pc_printf("ERR usage: T %u..%u\r\n", SERVO_T_MIN, SERVO_T_MAX);
      return;
    }
    s_default_t = t;
    pc_printf("OK default T=%04u ms\r\n", (unsigned)s_default_t);
  }
  else if (strcmp(cmd_upper, "STOP") == 0)
  {
    send_stop_all();
  }
  else if (strcmp(cmd_upper, "VER") == 0 ||
           strcmp(cmd_upper, "PID") == 0 ||
           strcmp(cmd_upper, "PRAD") == 0 ||
           strcmp(cmd_upper, "PMOD") == 0)
  {
    axis = 0U;
    if (argc >= 2 && !parse_axis(argv[1], &axis))
    {
      pc_write("ERR axis must be 0 or 1\r\n");
      return;
    }
    if (strcmp(cmd_upper, "VER") == 0)
    {
      send_query(axis, "PVER");
    }
    else if (strcmp(cmd_upper, "PID") == 0)
    {
      send_query(axis, "PID");
    }
    else if (strcmp(cmd_upper, "PRAD") == 0)
    {
      send_query(axis, "PRAD");
    }
    else
    {
      send_query(axis, "PMOD");
    }
  }
  else if (strcmp(cmd_upper, "LIMIT") == 0)
  {
    if (argc >= 2)
    {
      if (!parse_axis(argv[1], &axis))
      {
        pc_write("ERR axis must be 0 or 1\r\n");
        return;
      }
      pc_printf("ID=%03u P=%u..%u center=%u T=%u..%u ms\r\n",
                (unsigned)s_axis[axis].id, SERVO_P_MIN, SERVO_P_MAX,
                SERVO_P_CENTER, SERVO_T_MIN, SERVO_T_MAX);
    }
    else
    {
      pc_printf("ID=000 P=%u..%u center=%u\r\n", SERVO_P_MIN, SERVO_P_MAX, SERVO_P_CENTER);
      pc_printf("ID=001 P=%u..%u center=%u\r\n", SERVO_P_MIN, SERVO_P_MAX, SERVO_P_CENTER);
      pc_printf("T=%u..%u ms; angle=-135..+135 deg\r\n", SERVO_T_MIN, SERVO_T_MAX);
    }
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
  s_axis[0].current_p = SERVO_P_CENTER;
  s_axis[1].current_p = SERVO_P_CENTER;
  s_default_t = DEFAULT_TIME_MS;

  pc_write("\r\nRobomini ready: F401 task-3 dual-axis bus-servo, type HELP\r\n");
}

void App_Loop(void)
{
  poll_pc();
  poll_bus();
}
