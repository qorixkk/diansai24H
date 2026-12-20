#include "lora.h"                              /* 引入 ATK-MW1268D 驱动的公共接口。 */
#include "ti_msp_dl_config.h"                  /* 复用 SysConfig 已配置的 115200、8 位、无校验、1 位停止位。 */
#include <string.h>                            /* 用 memcpy 复制透传数据，保留中间的零字节。 */

#define LORA_UART UART_3_INST                  /* 硬件 UART1，PA8 接模块 RXD，PA9 可接模块 TXD。 */
#define LORA_RX_RING_SIZE 128U                 /* 反向调参接收环形缓冲容量（2 的幂）。 */

static LoRaPortMode port_mode = LORA_PORT_OFF; /* 未完成初始化时禁止误发数据。 */
static uint8_t tx_buffer[LORA_TX_CAPACITY];    /* 驱动持有一帧副本，调用者可立即复用原缓冲区。 */
static uint16_t tx_length;                     /* 本帧的有效字节数，不含字符串结束符。 */
static uint16_t tx_offset;                     /* 下一次应写入 UART 的字节下标。 */
static uint8_t rx_ring[LORA_RX_RING_SIZE];     /* 中断缓存反向接收字节，避免 4 字节硬件 FIFO 溢出。 */
static volatile uint8_t rx_head;               /* 中断写入位置。 */
static volatile uint8_t rx_tail;               /* 主循环读取位置。 */

static void lora_push_rx(uint8_t byte)         /* 将单个接收字节推入环形队列，满时丢弃新字节。 */
{
    uint8_t next = (uint8_t)((rx_head + 1U) & (LORA_RX_RING_SIZE - 1U));
    if (next != rx_tail) {
        rx_ring[rx_head] = byte;
        rx_head = next;
    }
}

void UART_3_INST_IRQHandler(void)              /* 接收 LoRa 模块发回的在线调参或应答字节。 */
{
    switch (DL_UART_Main_getPendingInterrupt(LORA_UART)) {
        case DL_UART_MAIN_IIDX_RX:
            while (!DL_UART_Main_isRXFIFOEmpty(LORA_UART)) {
                lora_push_rx((uint8_t)DL_UART_Main_receiveData(LORA_UART));
            }
            break;
        default:
            break;
    }
}

bool LoRa_TxBusy(void)                         /* 查询本地缓存和 UART 是否还有未发完的数据。 */
{                                              /* 未初始化时不访问外设寄存器。 */
    if (port_mode == LORA_PORT_OFF) {          /* 尚未接收过发送请求。 */
        return false;                          /* 本地没有待发送数据。 */
    }                                          /* 以下检查仅适用于已初始化的串口。 */
    return tx_offset < tx_length ||            /* 软件缓存还有未写入 UART 的字节。 */
           !DL_UART_Main_isTXFIFOEmpty(LORA_UART) || /* 硬件发送缓冲区仍有数据。 */
           DL_UART_Main_isBusy(LORA_UART);     /* 最后一个字节可能还在移位输出。 */
}                                              /* AUX 未接，不能据此判断无线发送是否结束。 */

bool LoRa_Init(LoRaPortMode mode)              /* 在 SYSCFG_DL_init 之后指定当前的串口用途。 */
{                                              /* 硬件引脚、电平和波特率由接线及 SysConfig 决定。 */
    if (!DL_UART_Main_isEnabled(LORA_UART) || LoRa_TxBusy()) { /* 未使能或仍在发送时不能切换。 */
        return false;                          /* 保留原有发送进度，禁止截断当前帧。 */
    }                                          /* 此时已没有待发送的旧数据。 */
    if (port_mode == LORA_PORT_OFF) {          /* 首次启用时为 PA9 开启内部上拉并打开 RX 中断。 */
        DL_GPIO_initPeripheralInputFunctionFeatures(
            GPIO_UART_3_IOMUX_RX, GPIO_UART_3_IOMUX_RX_FUNC,
            DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
            DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
        rx_head = rx_tail = 0U;
        DL_UART_Main_clearInterruptStatus(LORA_UART, DL_UART_MAIN_INTERRUPT_RX);
        DL_UART_Main_enableInterrupt(LORA_UART, DL_UART_MAIN_INTERRUPT_RX);
        NVIC_ClearPendingIRQ(UART_3_INST_INT_IRQN);
        NVIC_EnableIRQ(UART_3_INST_INT_IRQN);
    }
    port_mode = mode;                          /* 仅记录软件模式，不驱动 MD0，也不写模块参数。 */
    return true;                               /* 串口已就绪，不代表无线链路已建立。 */
}                                              /* 初始化过程不会自动发送任何指令。 */

bool LoRa_Send(const uint8_t *data, uint16_t len) /* 提交一帧二进制数据或文本，内容保持原样。 */
{                                              /* 先检查参数，避免空指针和越界写入。 */
    if (data == NULL || len == 0U || len > sizeof(tx_buffer)) { /* 长度必须在驱动容量内。 */
        return false;                          /* 不接收空帧，也不截断超长帧。 */
    }                                          /* 数据合法后检查发送通道。 */
    if (port_mode != LORA_PORT_DATA || LoRa_TxBusy()) { /* 配置期间或上一帧未发完时拒绝新帧。 */
        return false;                          /* 调用者可稍后重试，不在这里等待。 */
    }                                          /* 此时发送缓存可安全复用。 */
    memcpy(tx_buffer, data, len);              /* 按指定长度复制，透传数据不自动追加换行。 */
    tx_offset = 0U;                            /* 新帧从第一个字节开始发送。 */
    tx_length = len;                           /* 记录需要交给 UART 的总字节数。 */
    return true;                               /* 主循环后续调用 LoRa_Process 推进发送。 */
}                                              /* 提交过程不等待串口或无线链路。 */

bool LoRa_SendAT(const char *command)          /* 配置模式下提交一条指令，例如 AT 或 AT+MODEL?。 */
{                                              /* 先隔离配置指令与正常遥测数据。 */
    if (port_mode != LORA_PORT_AT || LoRa_TxBusy() || command == NULL) { /* 要求配置模式、串口空闲且指针有效。 */
        return false;                          /* 避免将指令当作普通无线数据发出。 */
    }                                          /* 以下处理以零结尾的指令字符串。 */
    if (command[0] != 'A' || command[1] != 'T') { /* 模块指令需要大写 AT 前缀。 */
        return false;                          /* 不接受空字符串或缺少前缀的指令。 */
    }                                          /* 前缀正确后检查剩余内容。 */
    uint16_t len = 0U;                         /* 统计指令长度，预留末尾的回车和换行。 */
    while (command[len] != '\0') {             /* 逐字节检查，限制读取长度。 */
        if (len >= sizeof(tx_buffer) - 2U ||   /* 超过容量时拒绝整条指令。 */
            command[len] == '\r' || command[len] == '\n') { /* 一次只接受一条指令。 */
            return false;                      /* 尚未更新发送长度，因此不会发出残缺指令。 */
        }                                      /* 当前字节通过检查。 */
        tx_buffer[len] = (uint8_t)command[len]; /* 复制有效指令字节。 */
        ++len;                                 /* 继续检查下一个字节。 */
    }                                          /* 本条指令的正文已全部复制。 */
    tx_buffer[len++] = '\r';                   /* 按厂商例程添加回车。 */
    tx_buffer[len++] = '\n';                   /* 添加换行，组成模块要求的行尾。 */
    tx_offset = 0U;                            /* 从指令前缀开始发送。 */
    tx_length = len;                           /* 发送长度包含行尾两个字节。 */
    return true;                               /* 是否执行成功需通过 LoRa_Read 读取模块应答。 */
}                                              /* 驱动不阻塞等待模块返回 OK。 */

void LoRa_Process(void)                        /* 每次主循环调用一次，分批送出待发字节。 */
{                                              /* 由发送偏移量判断是否有待处理数据。 */
    if (tx_offset >= tx_length) {              /* 空闲时不需要访问 UART。 */
        return;                                /* 立即把执行时间交还给主循环。 */
    }                                          /* 只处理尚未写入的部分。 */
    uint32_t written = DL_UART_Main_fillTXFIFO( /* 硬件缓冲区满时立即返回实际写入量。 */
        LORA_UART,                             /* 固定使用硬件 UART1。 */
        tx_buffer + tx_offset,                 /* 从上次停止的位置继续写入。 */
        tx_length - tx_offset);                /* 剩余长度限制本次最多写入的字节数。 */
    tx_offset += (uint16_t)written;            /* 本次写入零字节时保持原进度。 */
}                                              /* 不忙等，保证其他小车任务仍可执行。 */

uint16_t LoRa_Read(uint8_t *data, uint16_t size) /* 读取模块返回的原始字节，接收时需连接 PA9。 */
{                                              /* 调用者提供可写缓冲区及其容量。 */
    if (port_mode == LORA_PORT_OFF || data == NULL || size == 0U) { /* 检查驱动状态和缓冲区。 */
        return 0U;                             /* 无效请求不读取接收寄存器。 */
    }                                          /* 优先从中断环形队列取出已到达字节。 */
    uint16_t count = 0U;
    while (count < size && rx_tail != rx_head) {
        data[count++] = rx_ring[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1U) & (LORA_RX_RING_SIZE - 1U));
    }
    if (count < size && !DL_UART_Main_isRXFIFOEmpty(LORA_UART)) {
        count += (uint16_t)DL_UART_Main_drainRXFIFO(LORA_UART, data + count, size - count);
    }
    return count;                              /* 不等满包，按实际数量返回。 */
}                                              /* 上层按协议自行拼接分批到达的数据。 */
