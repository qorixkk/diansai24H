#include "headfile.h"

#define VOFA_QUEUE_SIZE 8U                     /* 最多暂存八条尚未处理的完整滑钮指令。 */
static volatile VofaCommand_t vofa_queue[VOFA_QUEUE_SIZE]; /* 中断发布完整帧，主循环按顺序消费。 */
static uint8_t vofa_write;                     /* 只有串口中断推进写位置。 */
static uint8_t vofa_read;                      /* 只有主循环推进读位置。 */
static uint8_t vofa_rx[VOFA_CMD_FRAME_SIZE];   /* 组帧缓冲独立于已经收齐的指令。 */
static uint8_t vofa_rx_index;                  /* 当前半帧已经收到的字节数。 */
static uint32_t vofa_last_rx_ms;               /* 上个字节的到达时刻，用于半帧超时。 */
static Motors_t *vofa_motors;                  /* 由初始化函数绑定左右轮速度环。 */

#define VOFA_RX_FRAME_TIMEOUT_MS 20U          /* 相邻字节间隔超过 20 ms 时放弃半帧。 */

static float Vofa_BytesToFloat(const uint8_t data[4])
{
    float value;

    memcpy(&value, data, sizeof(value));

    return value;
}

static void Vofa_UartReceiveByte(uint8_t byte)  /* UART0 中断逐字节组装滑钮指令。 */
{
    uint32_t now_ms = get_systick_ms();

    if ((vofa_rx_index > 0U) && ((now_ms - vofa_last_rx_ms) > VOFA_RX_FRAME_TIMEOUT_MS)) {
        vofa_rx_index = 0U;
    }
    vofa_last_rx_ms = now_ms;

    if (vofa_rx_index == 0U) {
        if (byte != '@') {
            return;
        }
    }

    vofa_rx[vofa_rx_index++] = byte;           /* 只写当前半帧，不触碰队列中的指令。 */

    if (vofa_rx_index >= VOFA_CMD_FRAME_SIZE) {
        vofa_rx_index = 0U;

        volatile VofaCommand_t *slot = &vofa_queue[vofa_write]; /* 找到当前写入位置。 */
        if (vofa_rx[4] != '=' || vofa_rx[9] != '!' || vofa_rx[10] != '#') { /* 帧头已在首字节检查。 */
            return;                           /* 分隔符或帧尾错误时整帧丢弃。 */
        }                                     /* 只交付格式正确的指令。 */
        if (slot->completion_flag) return;    /* 队列满时丢弃新帧，不在中断里等待。 */
        for (uint8_t i = 0U; i < VOFA_CMD_FRAME_SIZE; ++i) { /* 复制整条十一字节指令。 */
            slot->packet[i] = vofa_rx[i];     /* 保留浮点值中的零字节和特殊字符。 */
        }                                     /* 数据写完之后才能设置完成标志。 */
        slot->completion_flag = 1U;           /* 通知主循环本槽可以读取。 */
        vofa_write = (vofa_write + 1U) % VOFA_QUEUE_SIZE; /* 下一条指令使用下一槽。 */
    }
}

static Pid_t *Vofa_GetPid(uint8_t target)
{
    if (vofa_motors == NULL) {
        return NULL;
    }

    switch (target) {
        case VOFA_PID_LEFT:
            return vofa_motors->Left;

        case VOFA_PID_RIGHT:
            return vofa_motors->Right;

        case VOFA_PID_TURN:
            return vofa_motors->PidSelfTurn;

        case VOFA_PID_YAW:
            return vofa_motors->PidYaw;

        default:
            return NULL;
    }
}

static float *Vofa_GetPidParameter(Pid_t *pid, uint8_t parameter)
{
    if (pid == NULL) {
        return NULL;
    }

    switch (parameter) {
        case VOFA_PARAM_KP:
            return &pid->Kp;

        case VOFA_PARAM_KI:
            return &pid->Ki;

        case VOFA_PARAM_KD:
            return &pid->Kd;

        default:
            return NULL;
    }
}

static uint8_t Vofa_ApplyParameter(
    Pid_t *pid,
    uint8_t parameter,
    uint8_t operation,
    float value)
{
    float *pid_parameter;

    pid_parameter = Vofa_GetPidParameter(pid, parameter);
    if (pid_parameter == NULL) {
        return 0;
    }

    switch (operation) {
        case VOFA_DIRECT:
            *pid_parameter = value;
            break;

        case VOFA_INCREASE:
            *pid_parameter += value;
            break;

        case VOFA_DECREASE:
            *pid_parameter -= value;
            break;

        default:
            return 0;
    }

    if (*pid_parameter < 0.0f) {
        *pid_parameter = 0.0f;
    }

    if (*pid_parameter > 1000.0f) {
        *pid_parameter = 1000.0f;
    }

    PID_clear(pid);
    return 1;
}

static uint8_t Vofa_ParseCommand(const uint8_t *packet) /* 解析主循环取出的完整帧。 */
{
    uint8_t target;
    uint8_t parameter;
    uint8_t operation;
    float value;
    Pid_t *pid;

    target    = packet[1];                    /* 选择左轮、右轮或双轮。 */
    parameter = packet[2];                    /* 选择比例、积分或微分参数。 */
    operation = packet[3];                    /* 选择直接赋值、增加或减少。 */

    value = Vofa_BytesToFloat(&packet[5]);    /* 从同一帧读取四字节浮点值。 */

    /* 拒绝非有限数和越界参数，避免非法输入污染 PID。 */
    if (!isfinite(value) || (value < 0.0f) || (value > 1000.0f)) {
        return 0U;
    }

    if (vofa_motors == NULL) {
        return 0U;
    }

    /* S 指令同时调整左右轮速度环。 */
    if (target == VOFA_PID_SPEED) {
        uint8_t left_ok;
        uint8_t right_ok;

        left_ok = Vofa_ApplyParameter(
            vofa_motors->Left,
            parameter,
            operation,
            value);

        right_ok = Vofa_ApplyParameter(
            vofa_motors->Right,
            parameter,
            operation,
            value);

        return (uint8_t)(left_ok && right_ok);
    }

    pid = Vofa_GetPid(target);

    return Vofa_ApplyParameter(
        pid,
        parameter,
        operation,
        value);
}

void Vofa_Task(void)
{
    volatile VofaCommand_t *slot = &vofa_queue[vofa_read]; /* 主循环每轮最多处理一条指令。 */
    if (!slot->completion_flag) return;       /* 没收到完整帧时直接返回。 */
    uint8_t packet[VOFA_CMD_FRAME_SIZE];      /* 本地副本不受后续中断影响。 */
    for (uint8_t i = 0U; i < VOFA_CMD_FRAME_SIZE; ++i) { /* 取完十一字节后再释放槽位。 */
        packet[i] = slot->packet[i];          /* 复制同一条滑钮指令。 */
    }                                         /* 不清除下一条正在组装的指令。 */
    slot->completion_flag = 0U;               /* 允许中断再次使用此槽。 */
    vofa_read = (vofa_read + 1U) % VOFA_QUEUE_SIZE; /* 下次按顺序消费。 */
    (void)Vofa_ParseCommand(packet);          /* PID 参数仅在主循环中修改。 */
}

void Vofa_Init(Motors_t *motors)
{
    vofa_motors = motors;
    vofa_rx_index = 0;

    vofa_read = vofa_write = 0U;              /* 开启接收前复位读写位置。 */
    for (uint8_t i = 0U; i < VOFA_QUEUE_SIZE; ++i) { /* 清除所有待处理标记。 */
        vofa_queue[i].completion_flag = 0U;   /* 首条指令从空队列开始。 */
    }                                         /* 旧数据不会再次提交给 PID。 */

    DL_UART_Main_clearInterruptStatus(UART_2_INST, DL_UART_MAIN_INTERRUPT_RX);
    DL_UART_Main_enableInterrupt(UART_2_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_2_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
}

/* UART0 中断只接收字节，修改 PID 的工作交给主循环。 */
void UART_2_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_2_INST)) {
        case DL_UART_MAIN_IIDX_RX:
        {
            uint8_t byte;

            byte = (uint8_t)DL_UART_Main_receiveData(UART_2_INST);
            Vofa_UartReceiveByte(byte);
            break;
        }

        default:
            break;
    }
}
