#include "voice.h"

#include "main.h"
#include "uart.h"

/* 最长命令 "AVOID_OFF" 9 字符，12 给终止符和杂散字节留余量。 */
#define VOICE_LINE_MAX 12U

static uint8_t s_rx_byte;
static volatile uint8_t s_q[VOICE_QUEUE_LEN];
static volatile uint8_t s_head;
static volatile uint8_t s_tail;

static volatile uint16_t s_raw_count;
static volatile uint16_t s_count;
static volatile uint16_t s_drop;

static char s_line[VOICE_LINE_MAX];
static uint8_t s_len;

/*
 * 逐字符精确匹配，不用 strcmp / 字符串表。
 * 参考工程为了省 Flash 只比较前几个字符；这里有 8KB 余量，
 * 长度 + 全字符匹配可以避免噪声短行误触发“前进”之类的动作。
 * 模块固定发大写。
 */
static Voice_Id_t voice_match(const char *s, uint8_t len)
{
  switch (s[0])
  {
    case 'F':
      if ((len == 3U) && (s[1] == 'W') && (s[2] == 'D'))
      {
        return VOICE_FWD;
      }
      if ((len == 4U) && (s[1] == 'A') && (s[2] == 'S') && (s[3] == 'T'))
      {
        return VOICE_FASTER;
      }
      return VOICE_ID_INVALID;

    case 'B':
      return ((len == 4U) && (s[1] == 'A') && (s[2] == 'C') && (s[3] == 'K'))
             ? VOICE_BACK : VOICE_ID_INVALID;

    case 'L':
      return ((len == 4U) && (s[1] == 'E') && (s[2] == 'F') && (s[3] == 'T'))
             ? VOICE_LEFT : VOICE_ID_INVALID;

    case 'R':
      return ((len == 5U) && (s[1] == 'I') && (s[2] == 'G') &&
              (s[3] == 'H') && (s[4] == 'T'))
             ? VOICE_RIGHT : VOICE_ID_INVALID;

    case 'S':
      if ((len == 4U) && (s[1] == 'T') && (s[2] == 'O') && (s[3] == 'P'))
      {
        return VOICE_STOP;
      }
      if ((len == 4U) && (s[1] == 'L') && (s[2] == 'O') && (s[3] == 'W'))
      {
        return VOICE_SLOWER;
      }
      if ((len == 6U) && (s[1] == 'P') && (s[2] == 'D') &&
          (s[3] == '_') && (s[4] == 'O') && (s[5] == 'N'))
      {
        return VOICE_SPEED_ON;
      }
      if ((len == 7U) && (s[1] == 'P') && (s[2] == 'D') &&
          (s[3] == '_') && (s[4] == 'O') && (s[5] == 'F') && (s[6] == 'F'))
      {
        return VOICE_SPEED_OFF;
      }
      return VOICE_ID_INVALID;

    case 'T':
      return ((len == 5U) && (s[1] == 'R') && (s[2] == 'A') &&
              (s[3] == 'C') && (s[4] == 'K'))
             ? VOICE_LINE_ON : VOICE_ID_INVALID;

    case 'N':
      return ((len == 6U) && (s[1] == 'O') && (s[2] == 'R') &&
              (s[3] == 'M') && (s[4] == 'A') && (s[5] == 'L'))
             ? VOICE_SPEED_RESET : VOICE_ID_INVALID;

    case 'A':
      if ((len == 8U) && (s[1] == 'V') && (s[2] == 'O') && (s[3] == 'I') &&
          (s[4] == 'D') && (s[5] == '_') && (s[6] == 'O') && (s[7] == 'N'))
      {
        return VOICE_AVOID_ON;
      }
      if ((len == 9U) && (s[1] == 'V') && (s[2] == 'O') && (s[3] == 'I') &&
          (s[4] == 'D') && (s[5] == '_') && (s[6] == 'O') &&
          (s[7] == 'F') && (s[8] == 'F'))
      {
        return VOICE_AVOID_OFF;
      }
      return VOICE_ID_INVALID;

    default:
      return VOICE_ID_INVALID;
  }
}

static void voice_push(Voice_Id_t id)
{
  uint8_t next;

  if (id == VOICE_ID_INVALID)
  {
    if (s_drop < 0xFFFFU)
    {
      s_drop++;
    }
    return;
  }

  next = (uint8_t)((s_head + 1U) % VOICE_QUEUE_LEN);
  if (next != s_tail)
  {
    s_q[s_head] = (uint8_t)id;
    s_head = next;
    if (s_count < 0xFFFFU)
    {
      s_count++;
    }
  }
  else if (s_drop < 0xFFFFU)
  {
    s_drop++;
  }
}

void Voice_Init(void)
{
  s_head = 0U;
  s_tail = 0U;
  s_raw_count = 0U;
  s_count = 0U;
  s_drop = 0U;
  s_len = 0U;
  s_rx_byte = 0U;

  (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

uint8_t Voice_Pop(Voice_Id_t *id)
{
  uint8_t raw;

  if (s_tail == s_head)
  {
    return 0U;
  }

  raw = s_q[s_tail];
  s_tail = (uint8_t)((s_tail + 1U) % VOICE_QUEUE_LEN);

  if (id != 0)
  {
    *id = (Voice_Id_t)raw;
  }
  return 1U;
}

void Voice_RxIsr(void)
{
  uint8_t ch = s_rx_byte;

  /* 先重新挂接收：HAL 的单字节中断是一次性的。 */
  (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);

  if (s_raw_count < 0xFFFFU)
  {
    s_raw_count++;
  }

  if ((ch == (uint8_t)'\r') || (ch == (uint8_t)'\n'))
  {
    if (s_len > 0U)
    {
      s_line[s_len] = '\0';
      voice_push(voice_match(s_line, s_len));
      s_len = 0U;
    }
    return;
  }

  if (s_len >= (uint8_t)(VOICE_LINE_MAX - 1U))
  {
    s_len = 0U;
    if (s_drop < 0xFFFFU)
    {
      s_drop++;
    }
    return;
  }

  s_line[s_len] = (char)ch;
  s_len++;
}

void Voice_ErrIsr(void)
{
  __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_ORE);
  __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_FE);
  __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_PE);

  huart2.RxState = HAL_UART_STATE_READY;
  s_len = 0U;

  if (s_drop < 0xFFFFU)
  {
    s_drop++;
  }

  (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

uint16_t Voice_GetRawCount(void)
{
  return s_raw_count;
}

uint16_t Voice_GetCount(void)
{
  return s_count;
}

uint16_t Voice_GetDropCount(void)
{
  return s_drop;
}
