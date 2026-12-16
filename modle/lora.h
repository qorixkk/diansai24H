#ifndef LORA_H                                      /* 防止本头文件被重复包含。 */
#define LORA_H                                      /* 标记 LoRa 接口已经声明。 */

#include <stdbool.h>                                /* 使用布尔值表示操作是否成功。 */
#include <stdint.h>                                 /* 使用固定位宽的字节和长度类型。 */

#define LORA_TX_CAPACITY 240U                        /* 单次提交上限，按 ATK-MW1268D 出厂分包长度取值。 */

typedef enum {                                       /* 软件用途必须与模块实际的 MD0 电平一致。 */
    LORA_PORT_OFF = 0,                               /* 上电后驱动尚未初始化，不接受收发请求。 */
    LORA_PORT_DATA,                                  /* MD0 为低电平时使用串口透传。 */
    LORA_PORT_AT                                     /* MD0 为高电平时使用 AT 配置指令。 */
} LoRaPortMode;                                      /* 这里区分串口用途，不修改模块的无线工作模式。 */

/* 以下接口均由主循环调用，避免在中断与主循环中同时操作发送缓冲区。 */
bool LoRa_Init(LoRaPortMode mode);                   /* 在 SysConfig 初始化后调用，不切换 MD0 引脚。 */
bool LoRa_Send(const uint8_t *data, uint16_t len);   /* 复制一帧原始数据，返回真仅表示驱动已接收。 */
bool LoRa_SendAT(const char *command);               /* 仅配置模式可用，传入不带回车换行的 AT 指令。 */
void LoRa_Process(void);                             /* 每轮调用一次，继续发送上一轮未写完的字节。 */
bool LoRa_TxBusy(void);                              /* 检查本地发送状态，不代表无线端已收到数据。 */
uint16_t LoRa_Read(uint8_t *data, uint16_t size);    /* 轮询读取当前可用字节，返回实际长度，不补字符串结束符。 */

#endif                                               /* 结束 LoRa 接口声明。 */
