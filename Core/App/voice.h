#ifndef VOICE_H
#define VOICE_H

#include <stdint.h>

/*
 * ASR-PRO 语音模块：UART2（PA0/PA1，9600 8N1）。
 * 模块发送大写 ASCII 单词并以 CR/LF 结尾。
 * 接线：ASR-PRO PB5(TX)->PA1(RX)，PB6(RX)<-PA0(TX)。
 */

typedef enum
{
  VOICE_LINE_ON     = 0x01,  /* 开始循迹 */
  VOICE_STOP        = 0x02,  /* 停止 */
  VOICE_FWD         = 0x03,  /* 前进 */
  VOICE_BACK        = 0x04,  /* 后退 */
  VOICE_LEFT        = 0x05,  /* 左转 */
  VOICE_RIGHT       = 0x06,  /* 右转 */
  VOICE_FASTER      = 0x07,  /* 加速 */
  VOICE_SLOWER      = 0x08,  /* 减速 */
  VOICE_SPEED_RESET = 0x09,  /* 正常速度 */
  VOICE_AVOID_ON    = 0x0A,  /* 语音“打开避障”：进入方向跟随 */
  VOICE_AVOID_OFF   = 0x0B,  /* 语音“关闭避障”：退出方向跟随 */
  VOICE_ID_INVALID  = 0xFF
} Voice_Id_t;

/* 命令队列深度；语音命令间隔以秒计，8 足够。 */
#define VOICE_QUEUE_LEN 8

void Voice_Init(void);

/* 取一条命令；返回 1 = 取到，0 = 队列空。 */
uint8_t Voice_Pop(Voice_Id_t *id);

/* 由 uart.c 的 UART2 完成/错误回调调用，应用层不要直接调。 */
void Voice_RxIsr(void);
void Voice_ErrIsr(void);

#endif
