#ifndef VOICE_H
#define VOICE_H

#include <stdint.h>

/*
 * ASR-PRO 语音模块：UART2（PA0/PA1，9600 8N1）。
 * 模块发送大写 ASCII 单词并以 CR/LF 结尾。
 * 接线：ASR-PRO PB5(TX)->PA1(RX)，PB6(RX)<-PA0(TX)。
 *
 * 超声波调试提示的串口约定：
 *   - ASR-PRO -> 单片机："ULTRA_ON" / "ULTRA_OFF"（CR/LF 结尾）；
 *   - 单片机 -> ASR-PRO："SPEAK_A"（不加换行，通知播放“滴”）。
 * 舵机回正：
 *   - ASR-PRO -> 单片机："CENTER"（CR/LF 结尾）。
 * 定距跟随提速：
 *   - 单片机 -> ASR-PRO："SPEAK_GO"（不加换行，通知播放“我来啦”）。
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
  VOICE_FOLLOW_DIR_ON  = 0x0A,  /* 开始方向跟随 */
  VOICE_FOLLOW_DIR_OFF = 0x0B,  /* 关闭方向跟随 */
  VOICE_FOLLOW_DIST_ON  = 0x0C, /* 开始定距跟随 */
  VOICE_FOLLOW_DIST_OFF = 0x0D, /* 关闭定距跟随 */
  VOICE_AVOID_ON     = 0x0E,  /* 开启避障 */
  VOICE_AVOID_OFF    = 0x0F,  /* 关闭避障 */
  VOICE_ORBIT_ON     = 0x10,  /* 开始环绕障碍 */
  VOICE_ORBIT_OFF    = 0x11,  /* 关闭环绕障碍 */
  VOICE_PARK_IN      = 0x12,  /* 倒车入库 */
  VOICE_ULTRA_ON     = 0x13,  /* 开启超声波调试提示 */
  VOICE_ULTRA_OFF    = 0x14,  /* 关闭超声波调试提示 */
  VOICE_SERVO_CENTER = 0x15,  /* 超声波回正：仅舵机回中 */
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

/* 由泊车流程在停稳满 3 s 后调用，通知 ASR-PRO 播报“出库”。 */
void Voice_SpeakParkExit(void);

/* 超声波调试提示进入 20 cm 范围时，通知 ASR-PRO 播报“滴”。 */
void Voice_SpeakA(void);

/* 定距跟随进入提速阶段时，通知 ASR-PRO 播报“我来啦”。 */
void Voice_SpeakFollowFast(void);

/*
 * 由循迹模块每完成一圈调用，通知 ASR-PRO 播报“第一圈”…“第九圈”。
 * 超过第九圈的计数仍保留，但不再发送播报词条。
 */
void Voice_SpeakLap(uint16_t lap);

#endif
