/**
 * @file  screen.h
 * @brief 淘晶驰(TJC)串口屏 - 传输层
 *        接 USART10: PE2=RX(接屏TX), PE3=TX(接屏RX), 115200 8-N-1
 *
 *        屏 -> 单片机: 0x55 cmd arg 0x0D 0x0A
 *        单片机 -> 屏: 淘晶驰字符串指令 + 结束符 FF FF FF
 */

#ifndef __SCREEN_H__
#define __SCREEN_H__

#include "stdint.h"

/* 1: 串口屏占用 USART10 */
#define SCREEN_USE_USART10   1

void     Screen_Init(void);                                  /* 上电: 清缓冲 */
void     Screen_Task(void);                                  /* 20ms: 发送 + 分帧 */
void     Screen_OnRxBytes(const uint8_t *buf, uint16_t len); /* 串口收回调里调 */
int      Screen_Printf(const char *fmt, ...);                /* 自动补 FF FF FF */
int      Screen_Cmd(const char *cmd);
uint8_t  Screen_TakeCmd(uint8_t *cmd, uint8_t *arg);         /* 取一个屏发来的命令 */
uint8_t  Screen_IsOnline(void);

#endif /* __SCREEN_H__ */
