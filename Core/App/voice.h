#ifndef VOICE_H
#define VOICE_H

#include <stdint.h>

/*
 * ASR-PRO 语音模块，UART2（PA0/PA1，9600 8N1）。
 *
 * 模块烧的是天问 Block 的“赤兔语音指令”修正版：
 *   识别成功后 Serial1.println("TRACK") / "STOP" / "FWD" ...，
 *   所以线上是 ASCII 单词 + CR/LF，不是裸 ID。
 *
 * 接线是交叉的：
 *   ASR-PRO PB5 (TX) -> PY32 PA1 (UART2_RX)
 *   ASR-PRO PB6 (RX) <- PY32 PA0 (UART2_TX)
 *
 * 注意：唤醒词“你好赤兔”在模块里没有串口输出，模块自己会播“我在”，
 * 所以 VOICE_WAKE 只是枚举里保留，正常情况下不会从串口收到。
 */

typedef enum
{
  VOICE_WAKE        = 0x00,  /* 你好赤兔（模块本地应答） */
  VOICE_LINE_ON     = 0x01,  /* 开始循迹 */
  VOICE_STOP        = 0x02,  /* 停止 */
  VOICE_FWD         = 0x03,  /* 前进 */
  VOICE_BACK        = 0x04,  /* 后退 */
  VOICE_LEFT        = 0x05,  /* 左转 */
  VOICE_RIGHT       = 0x06,  /* 右转 */
  VOICE_FASTER      = 0x07,  /* 加速 */
  VOICE_SLOWER      = 0x08,  /* 减速 */
  VOICE_SPEED_RESET = 0x09,  /* 正常速度 */
  VOICE_AVOID_ON    = 0x0A,  /* 开启避障（下一步） */
  VOICE_AVOID_OFF   = 0x0B,  /* 关闭避障（下一步） */
  VOICE_SPEED_ON    = 0x0C,  /* 开始测速（下一步） */
  VOICE_SPEED_OFF   = 0x0D,  /* 关闭测速（下一步） */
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

uint16_t Voice_GetRawCount(void);
uint16_t Voice_GetCount(void);
uint16_t Voice_GetDropCount(void);

#endif
