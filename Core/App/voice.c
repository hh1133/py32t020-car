#include "voice.h"

#include "main.h"
#include "uart.h"

/* 最长命令 "ORBIT_OFF" 9 字符，12 给终止符和杂散字节留余量。 */
#define VOICE_LINE_MAX 12U

static uint8_t s_rx_byte;
static volatile uint8_t s_q[VOICE_QUEUE_LEN];
static volatile uint8_t s_head;
static volatile uint8_t s_tail;

static char s_line[VOICE_LINE_MAX];
static uint8_t s_len;

/* ASR-PRO 串口接收块按完整字符串比对，发送时不加换行。 */
static uint8_t s_park_exit_prompt[] = "SPEAK_OUT";
static uint8_t s_ultrasonic_alert_prompt[] = "SPEAK_A";
static uint8_t s_follow_fast_prompt[] = "SPEAK_GO";
#define VOICE_LAP_MAX 9U

/*
 * 精确匹配完整命令，避免串口噪声误触发动作。模块固定发大写。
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

    case 'C':
      return ((len == 6U) && (s[1] == 'E') && (s[2] == 'N') &&
              (s[3] == 'T') && (s[4] == 'E') && (s[5] == 'R'))
             ? VOICE_SERVO_CENTER : VOICE_ID_INVALID;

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
      return VOICE_ID_INVALID;

    case 'T':
      return ((len == 5U) && (s[1] == 'R') && (s[2] == 'A') &&
              (s[3] == 'C') && (s[4] == 'K'))
             ? VOICE_LINE_ON : VOICE_ID_INVALID;

    case 'N':
      return ((len == 6U) && (s[1] == 'O') && (s[2] == 'R') &&
              (s[3] == 'M') && (s[4] == 'A') && (s[5] == 'L'))
             ? VOICE_SPEED_RESET : VOICE_ID_INVALID;

    case 'D':
      if ((len == 6U) && (s[1] == 'I') && (s[2] == 'R') &&
          (s[3] == '_') && (s[4] == 'O') && (s[5] == 'N'))
      {
        return VOICE_FOLLOW_DIR_ON;
      }
      if ((len == 7U) && (s[1] == 'I') && (s[2] == 'R') &&
          (s[3] == '_') && (s[4] == 'O') && (s[5] == 'F') && (s[6] == 'F'))
      {
        return VOICE_FOLLOW_DIR_OFF;
      }
      if ((len == 7U) && (s[1] == 'I') && (s[2] == 'S') && (s[3] == 'T') &&
          (s[4] == '_') && (s[5] == 'O') && (s[6] == 'N'))
      {
        return VOICE_FOLLOW_DIST_ON;
      }
      if ((len == 8U) && (s[1] == 'I') && (s[2] == 'S') && (s[3] == 'T') &&
          (s[4] == '_') && (s[5] == 'O') && (s[6] == 'F') && (s[7] == 'F'))
      {
        return VOICE_FOLLOW_DIST_OFF;
      }
      return VOICE_ID_INVALID;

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

    case 'O':
      if ((len == 8U) && (s[1] == 'R') && (s[2] == 'B') &&
          (s[3] == 'I') && (s[4] == 'T') && (s[5] == '_') &&
          (s[6] == 'O') && (s[7] == 'N'))
      {
        return VOICE_ORBIT_ON;
      }
      if ((len == 9U) && (s[1] == 'R') && (s[2] == 'B') &&
          (s[3] == 'I') && (s[4] == 'T') && (s[5] == '_') &&
          (s[6] == 'O') && (s[7] == 'F') && (s[8] == 'F'))
      {
        return VOICE_ORBIT_OFF;
      }
      return VOICE_ID_INVALID;

    case 'P':
      return ((len == 7U) && (s[1] == 'A') && (s[2] == 'R') &&
              (s[3] == 'K') && (s[4] == '_') && (s[5] == 'I') &&
              (s[6] == 'N'))
             ? VOICE_PARK_IN : VOICE_ID_INVALID;

    case 'U':
      if ((len == 8U) && (s[1] == 'L') && (s[2] == 'T') &&
          (s[3] == 'R') && (s[4] == 'A') && (s[5] == '_') &&
          (s[6] == 'O') && (s[7] == 'N'))
      {
        return VOICE_ULTRA_ON;
      }
      if ((len == 9U) && (s[1] == 'L') && (s[2] == 'T') &&
          (s[3] == 'R') && (s[4] == 'A') && (s[5] == '_') &&
          (s[6] == 'O') && (s[7] == 'F') && (s[8] == 'F'))
      {
        return VOICE_ULTRA_OFF;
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
    return;
  }

  next = (uint8_t)((s_head + 1U) % VOICE_QUEUE_LEN);
  if (next != s_tail)
  {
    s_q[s_head] = (uint8_t)id;
    s_head = next;
  }
}

void Voice_Init(void)
{
  s_head = 0U;
  s_tail = 0U;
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

  (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
}

void Voice_SpeakParkExit(void)
{
  (void)HAL_UART_Transmit(&huart2, s_park_exit_prompt,
                          (uint16_t)(sizeof(s_park_exit_prompt) - 1U),
                          50U);
}

void Voice_SpeakA(void)
{
  (void)HAL_UART_Transmit(&huart2, s_ultrasonic_alert_prompt,
                          (uint16_t)(sizeof(s_ultrasonic_alert_prompt) - 1U),
                          50U);
}

void Voice_SpeakFollowFast(void)
{
  (void)HAL_UART_Transmit(&huart2, s_follow_fast_prompt,
                          (uint16_t)(sizeof(s_follow_fast_prompt) - 1U),
                          50U);
}

void Voice_SpeakLap(uint16_t lap)
{
  char token[] = "LAP_0";

  if ((lap == 0U) || (lap > VOICE_LAP_MAX))
  {
    return;
  }

  token[4] = (char)('0' + (char)lap);
  (void)HAL_UART_Transmit(&huart2, (uint8_t *)token, 5U, 50U);
}
