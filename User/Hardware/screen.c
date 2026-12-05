/**
 * @file  screen.c
 * @brief 淘晶驰(TJC)串口屏 - 传输层
 *        发送: 环形队列 + 串口DMA, 由 Screen_Task 节流发出, 不阻塞调用者
 *        接收: DMA 空闲中断搬进环形缓冲, Screen_Task 里分帧
 */

#include "screen.h"
#include "usart.h"
#include "stm32h7xx_hal.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern UART_HandleTypeDef huart10;

#define TX_RING_SIZE   512
#define RX_RING_SIZE   128
#define STAGE_SIZE     96
#define CMD_QUEUE_SIZE 4
#define FRAME_MAX      10

/* 发送 */
static uint8_t           tx_ring[TX_RING_SIZE];
static volatile uint16_t tx_head = 0;
static volatile uint16_t tx_tail = 0;
static uint8_t           stage[STAGE_SIZE];
static uint32_t          last_tx_tick = 0;

/* 接收 */
static uint8_t           rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static volatile uint32_t last_rx_tick = 0;

/* 命令队列 */
static volatile uint8_t  cmdq_cmd[CMD_QUEUE_SIZE];
static volatile uint8_t  cmdq_arg[CMD_QUEUE_SIZE];
static volatile uint8_t  cmdq_head = 0;
static volatile uint8_t  cmdq_tail = 0;

static uint8_t  online = 0;
static uint8_t  frame[FRAME_MAX];
static uint8_t  frame_len = 0;

/* ==================== 发送 ==================== */

static void screen_put(const uint8_t *data, uint16_t len)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (uint16_t i = 0; i < len; i++)
    {
        uint16_t next = (uint16_t)((tx_head + 1U) % TX_RING_SIZE);
        if (next == tx_tail) /* 队列满, 丢弃 */
        {
            break;
        }
        tx_ring[tx_head] = data[i];
        tx_head = next;
    }
    if (primask == 0U)
    {
        __enable_irq();
    }
}

int Screen_Cmd(const char *cmd)
{
    static const uint8_t tail[3] = {0xFF, 0xFF, 0xFF};
    uint16_t len;

    if (cmd == NULL)
    {
        return -1;
    }
    len = (uint16_t)strlen(cmd);
    if (len > (uint16_t)(TX_RING_SIZE - 8))
    {
        len = (uint16_t)(TX_RING_SIZE - 8);
    }
    screen_put((const uint8_t *)cmd, len);
    screen_put(tail, 3);
    return (int)len;
}

int Screen_Printf(const char *fmt, ...)
{
    char    buf[128];
    int     n;
    va_list ap;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf) - 3U, fmt, ap);
    va_end(ap);

    if (n < 0)
    {
        return n;
    }
    if (n > (int)(sizeof(buf) - 3U))
    {
        n = (int)(sizeof(buf) - 3U);
    }
    buf[n++] = (char)0xFF;
    buf[n++] = (char)0xFF;
    buf[n++] = (char)0xFF;
    screen_put((const uint8_t *)buf, (uint16_t)n);
    return n;
}

/* ==================== 接收 ==================== */

void Screen_OnRxBytes(const uint8_t *buf, uint16_t len)
{
    uint16_t next;

    if (buf == NULL)
    {
        return;
    }
    last_rx_tick = HAL_GetTick();

    for (uint16_t i = 0; i < len; i++)
    {
        next = (uint16_t)((rx_head + 1U) % RX_RING_SIZE);
        if (next == rx_tail)
        {
            return; /* 缓冲满, 丢弃 */
        }
        rx_ring[rx_head] = buf[i];
        rx_head = next;
    }
}

static void cmd_push(uint8_t cmd, uint8_t arg)
{
    uint8_t next = (uint8_t)((cmdq_head + 1U) % CMD_QUEUE_SIZE);

    if (next == cmdq_tail)
    {
        cmdq_tail = (uint8_t)((cmdq_tail + 1U) % CMD_QUEUE_SIZE);
    }
    cmdq_cmd[cmdq_head] = cmd;
    cmdq_arg[cmdq_head] = arg;
    cmdq_head = next;
}

uint8_t Screen_TakeCmd(uint8_t *cmd, uint8_t *arg)
{
    if (cmdq_head == cmdq_tail)
    {
        return 0;
    }
    if (cmd != NULL)
    {
        *cmd = cmdq_cmd[cmdq_tail];
    }
    if (arg != NULL)
    {
        *arg = cmdq_arg[cmdq_tail];
    }
    cmdq_tail = (uint8_t)((cmdq_tail + 1U) % CMD_QUEUE_SIZE);
    return 1;
}

/**
 * @brief 逐字节分帧
 *        自定义帧: 0x55 cmd arg 0x0D 0x0A
 *        屏的应答(FF FF FF 结尾)直接丢弃
 */
static void frame_parse(uint8_t b)
{
    if (frame_len >= FRAME_MAX)
    {
        frame_len = 0;
    }
    frame[frame_len++] = b;

    if ((b == 0x0AU) && (frame_len >= 4U) && (frame[0] == 0x55U))
    {
        if (frame[frame_len - 2U] == 0x0DU)
        {
            cmd_push(frame[1], frame[2]);
        }
        frame_len = 0;
        return;
    }

    if ((frame_len >= 3U) && (frame[frame_len - 1U] == 0xFFU) &&
        (frame[frame_len - 2U] == 0xFFU) && (frame[frame_len - 3U] == 0xFFU))
    {
        frame_len = 0;
        return;
    }

    if ((frame_len == 1U) && (frame[0] != 0x55U))
    {
        frame_len = 0; /* 帧首必须是 0x55 */
    }
}

/* ==================== 任务 ==================== */

void Screen_Task(void)
{
    uint32_t now = HAL_GetTick();
    uint16_t avail;
    uint16_t n;

    /* 发送: 有数据 + 间隔够 + 串口空闲 */
    if ((tx_head != tx_tail) &&
        ((now - last_tx_tick) >= 8U) &&
        (huart10.gState == HAL_UART_STATE_READY))
    {
        avail = (uint16_t)((tx_head + TX_RING_SIZE - tx_tail) % TX_RING_SIZE);
        n = (avail > STAGE_SIZE) ? STAGE_SIZE : avail;
        for (uint16_t i = 0; i < n; i++)
        {
            stage[i] = tx_ring[(uint16_t)((tx_tail + i) % TX_RING_SIZE)];
        }
        tx_tail = (uint16_t)((tx_tail + n) % TX_RING_SIZE);
        (void)HAL_UART_Transmit_DMA(&huart10, stage, n);
        last_tx_tick = now;
    }

    /* 接收分帧 */
    while (rx_tail != rx_head)
    {
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_RING_SIZE);
        frame_parse(b);
    }

    online = ((now - last_rx_tick) < 800U) ? 1U : 0U;
}

void Screen_Init(void)
{
    static const uint8_t flush[4] = {0x00, 0xFF, 0xFF, 0xFF};

    tx_head = 0;
    tx_tail = 0;
    rx_head = 0;
    rx_tail = 0;
    cmdq_head = 0;
    cmdq_tail = 0;
    frame_len = 0;
    last_rx_tick = HAL_GetTick();

    /* 上电先发 00 FF FF FF, 清掉串口上的杂波 */
    screen_put(flush, 4);
    (void)Screen_Cmd("bkcmd=3"); /* 3 = 成功也回包(01 FF FF FF), 用作链路心跳 */
}

uint8_t Screen_IsOnline(void)
{
    return online;
}
