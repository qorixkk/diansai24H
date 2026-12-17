#include "send.h"                                      /* UART2 非阻塞发送接口。 */
#include "uart.h"                                      /* 复用环形队列类型和已用长度计算。 */
#include "ti_msp_dl_config.h"                          /* 硬件 UART2 已由 SysConfig 配置为 115200 8N1。 */
#include <string.h>                                    /* 复制任意二进制数据，包括零字节。 */

#define BOARD_UART UART_1_INST                         /* 硬件 UART2 的 TX 引脚为 PA21。 */
#define BOARD_TX_IRQ DL_UART_MAIN_INTERRUPT_TX         /* 发送寄存器可写时触发中断。 */

static RingQueue_t tx_queue;                           /* UART2 专用发送队列，独立于 UART3 接收队列。 */
static bool tx_ready;                                  /* 只允许初始化成功后提交数据。 */

void UART2_TxInit(void)                                /* 硬件初始化后调用一次，重复调用不清空队列。 */
{                                                      /* 不改变 SysConfig 中的波特率或引脚。 */
    if (tx_ready || !DL_UART_Main_isEnabled(BOARD_UART)) return; /* 避免重复配置或使用未启用的外设。 */
    if ((DL_UART_Main_getDirection(BOARD_UART) & DL_UART_MAIN_DIRECTION_TX) == 0U) return; /* 确认允许发送。 */
    DL_UART_Main_disableInterrupt(BOARD_UART, DL_UART_MAIN_INTERRUPT_RX | BOARD_TX_IRQ); /* 单向通信，关闭未用的接收中断。 */
    DL_UART_Main_clearInterruptStatus(BOARD_UART, BOARD_TX_IRQ); /* 去掉上电时遗留的发送标志。 */
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);         /* 清除控制器中的旧中断请求。 */
    NVIC_SetPriority(UART_1_INST_INT_IRQN, 1U);         /* 让默认优先级为零的控制定时器优先执行。 */
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN);               /* 队列为空时外设的发送中断仍然关闭。 */
    tx_ready = true;                                   /* 允许主循环开始提交数据。 */
}                                                      /* 静态队列上电时已清零。 */

bool UART2_TxBusy(void)                                /* 判断本地是否还有尚未送出的数据。 */
{                                                      /* 此状态不代表副板是否已经收到。 */
    if (!tx_ready) return false;                       /* 初始化前不读取串口寄存器。 */
    return tx_queue.head != tx_queue.tail ||           /* 仍有数据在环形队列中。 */
           !DL_UART_Main_isTXFIFOEmpty(BOARD_UART) ||  /* 硬件发送缓冲尚未清空。 */
           DL_UART_Main_isBusy(BOARD_UART);            /* 最后一个字节可能还在移位输出。 */
}                                                      /* 即使硬件忙，队列有空间时仍然能提交新帧。 */

bool UART2_Send(const uint8_t *data, uint16_t len)     /* 主循环一次提交完整数据块。 */
{                                                      /* 先判断空间，再复制并发布新的写位置。 */
    if (!tx_ready || !data || !len || len > UART2_TX_CAPACITY) return false; /* 拒绝无效请求。 */
    if (!DL_UART_Main_isEnabled(BOARD_UART)) return false; /* 外设关闭时拒绝新数据。 */
    uint16_t free_bytes = RING_BUF_SIZE - 1U - ring_queue_get_size(&tx_queue); /* 留一格区分空和满。 */
    if (len > free_bytes) return false;                /* 空间不足时保留原队列，整帧返回失败。 */
    uint16_t tail = tx_queue.tail;                     /* 写位置只由主循环推进。 */
    uint16_t first = RING_BUF_SIZE - tail;             /* 从写位置到数组末尾可连续存放的字节数。 */
    if (first > len) first = len;                      /* 不跨界时一次复制即可。 */
    memcpy(&tx_queue.buffer[tail], data, first);       /* 先填充数组尾部。 */
    if (len > first) {                                 /* 跨界时剩余部分从数组头部继续。 */
        memcpy(tx_queue.buffer, data + first, len - first); /* 仍然保留旧写位置，防止中断读到半帧。 */
    }                                                  /* 两段数据已经全部写好。 */
    __DMB();                                           /* 确保数据写入先于新写位置对中断可见。 */
    tx_queue.tail = (uint16_t)((tail + len) % RING_BUF_SIZE); /* 一次发布本次提交的全部字节。 */
    UART2_Process();                                   /* 若发送器已空闲，触发第一轮发送。 */
    return true;                                       /* 调用方现在可以复用原缓冲区。 */
}                                                      /* 全程不等待硬件把数据发完。 */

void UART2_Process(void)                               /* 已经在发送时由硬件中断继续推进。 */
{                                                      /* 兼容主循环调用，也可仅依靠提交时的自动唤醒。 */
    if (!tx_ready || tx_queue.head == tx_queue.tail) return; /* 无待发数据时直接返回。 */
    if (!DL_UART_Main_isEnabled(BOARD_UART)) return;   /* 硬件暂停时保留队列。 */
    if (DL_UART_Main_getEnabledInterrupts(BOARD_UART, BOARD_TX_IRQ)) return; /* 正在发送时避免重复触发。 */
    DL_UART_Main_enableInterrupt(BOARD_UART, BOARD_TX_IRQ); /* 后续字节由硬件可写事件驱动。 */
    NVIC_SetPendingIRQ(UART_1_INST_INT_IRQN);          /* 主动启动空闲串口，避免等待首个硬件事件。 */
}                                                      /* 主循环本身不读取队列或写发送寄存器。 */

void UART_1_INST_IRQHandler(void)                      /* UART2 发送中断是队列的唯一消费者。 */
{                                                      /* 只处理本串口的发送事件。 */
    DL_UART_Main_clearInterruptStatus(BOARD_UART, BOARD_TX_IRQ); /* 应答本次请求，允许后续可写事件触发。 */
    uint16_t head = tx_queue.head;                     /* 保存下一待发字节的位置。 */
    uint16_t tail = tx_queue.tail;                     /* 本轮只发送已经完整入队的数据。 */
    while (head != tail) {                             /* 硬件有空位时才继续写入。 */
        if (!DL_UART_Main_transmitDataCheck(BOARD_UART, tx_queue.buffer[head])) break; /* 写满时立即退出。 */
        head = (uint16_t)((head + 1U) % RING_BUF_SIZE); /* 只有写入成功后才跨过该字节。 */
    }                                                  /* 未写入的字节留给下一次发送中断。 */
    tx_queue.head = head;                             /* 释放已经交给硬件的队列空间。 */
    if (head == tail) {                                /* 软件队列为空后无需继续请求发送中断。 */
        DL_UART_Main_disableInterrupt(BOARD_UART, BOARD_TX_IRQ); /* 硬件仍会正常发送最后一个字节。 */
    }                                                  /* 下次提交数据时重新唤醒。 */
}                                                      /* 尽快返回电机控制等其他任务。 */
