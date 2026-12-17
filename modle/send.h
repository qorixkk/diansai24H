#ifndef UART2_SEND_H                                   /* 防止重复包含 UART2 发送接口。 */
#define UART2_SEND_H                                   /* 标记本头文件已经加载。 */

#include <stdbool.h>                                   /* 使用布尔值报告忙闲和提交结果。 */
#include <stdint.h>                                    /* 使用固定宽度的字节和长度类型。 */

#define UART2_TX_CAPACITY 261U                         /* 单次最多提交 255 字节载荷和 6 字节协议开销。 */

/* 主循环是唯一写入者，UART2 中断是唯一读取者，禁止从其他中断提交数据。 */
void UART2_TxInit(void);                               /* 在 SYSCFG_DL_init() 之后初始化发送中断。 */
bool UART2_TxBusy(void);                               /* 队列或硬件忙时返回真，此时仍可尝试排队。 */
bool UART2_Send(const uint8_t *data, uint16_t len);    /* 全部字节入队才返回真，失败不会写入半帧。 */
void UART2_Process(void);                              /* 唤醒有待发数据的串口，提交成功时自动调用。 */

#endif                                                 /* 结束 UART2 发送接口声明。 */
