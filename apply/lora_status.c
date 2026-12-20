#include "lora_status.h"                      /* 引入整车状态和上报任务声明。 */
#include "app_config.h"                       /* 读取上报间隔与圆周率常量。 */
#include "Delay.h"                            /* 获取系统启动后的毫秒计数。 */
#include "ICM42688.h"                         /* 读取陀螺仪 Z 轴真实转向角速度。 */
#include "lora.h"                             /* 通过底层驱动收发数据，应用层不直接操作 UART。 */
#include "motor.h"                            /* 读取已写入电机定时器的两路 PWM 占空比。 */
#include "pid.h"                              /* 在线更新 PID 参数后复位积分与历史缓存。 */
#include "uart.h"                             /* 复用 UART_0_INST 的接收队列与协议校验。 */
#include <stdio.h>                            /* 使用有长度限制的 snprintf 组帧。 */

#define LORA_CMD_MAX_LEN 64U                  /* 单条反向在线调参指令的最大长度。 */

static char line[LORA_TX_CAPACITY + 1U];       /* 预留完整透传帧和文本结束符的空间。 */

static UartSnapshot latest_rx;                /* 新数据只更新这个缓冲区。 */
static UartSnapshot sending_rx;               /* 长帧分片期间固定原始内容，避免串帧。 */
static uint16_t rx_offset;                    /* 下一片的起始字节，零表示可切到最新帧。 */

static char cmd_buf[LORA_CMD_MAX_LEN];        /* 拼接上位机通过 LoRa 发来的调参行。 */
static uint8_t cmd_len;                       /* 当前已累积的指令字符数。 */
static uint16_t cfg_ack;                      /* 最近一次成功应用的调参指令序号。 */
static uint8_t cfg_burst = 2U;                /* 上电及改参后连续附带 K= 参数回读的帧数。 */

static int hex_nibble(char c)                 /* 解析单个大写或小写十六进制字符。 */
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parse_u32(const char **p, const char *end, uint32_t max_val, uint32_t *out)
{
    const char *s = *p;
    uint32_t val = 0U;
    if (s >= end || *s < '0' || *s > '9') {
        return false;
    }
    while (s < end && *s >= '0' && *s <= '9') {
        uint32_t digit = (uint32_t)(*s - '0');
        if (val > (max_val - digit) / 10U) {
            return false;
        }
        val = val * 10U + digit;
        ++s;
    }
    *p = s;
    *out = val;
    return true;
}

static void apply_pid_milli(Pid_t *pid, uint32_t kp_m, uint32_t ki_m, uint32_t kd_m)
{
    if (pid == NULL) {
        return;
    }
    pid->Kp = (fp32)kp_m * 0.001f;
    pid->Ki = (fp32)ki_m * 0.001f;
    pid->Kd = (fp32)kd_m * 0.001f;
    PID_clear(pid);
}

/* 解析上位机反向调参帧：CFG <id> <T|Y|S|L|R|Q> <kp_milli> <ki_milli> <kd_milli>*HH */
static void handle_cfg_line(const char *cmd, uint8_t len, const Car_t *car)
{
    if (len < 14U || car == NULL || car->Motors == NULL) {
        return;
    }
    if (cmd[0] != 'C' || cmd[1] != 'F' || cmd[2] != 'G' || cmd[3] != ' ' || cmd[len - 3U] != '*') {
        return;
    }
    int hi = hex_nibble(cmd[len - 2U]);
    int lo = hex_nibble(cmd[len - 1U]);
    if (hi < 0 || lo < 0) {
        return;
    }
    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < (uint8_t)(len - 3U); ++i) {
        sum ^= (uint8_t)cmd[i];
    }
    if (sum != (uint8_t)((hi << 4) | lo)) {
        return;
    }

    const char *p = cmd + 4;
    const char *star = cmd + (len - 3U);
    uint32_t id = 0U, kp_m = 0U, ki_m = 0U, kd_m = 0U;
    if (!parse_u32(&p, star, 65535U, &id) || p >= star || *p != ' ') {
        return;
    }
    ++p;
    if (p >= star) {
        return;
    }
    char target = *p++;
    if (p >= star || *p != ' ') {
        return;
    }
    ++p;
    if (!parse_u32(&p, star, 1000000U, &kp_m) || p >= star || *p++ != ' ') {
        return;
    }
    if (!parse_u32(&p, star, 1000000U, &ki_m) || p >= star || *p++ != ' ') {
        return;
    }
    if (!parse_u32(&p, star, 1000000U, &kd_m) || p != star) {
        return;
    }

    Motors_t *m = car->Motors;
    switch (target) {
        case 'T':
            apply_pid_milli(m->PidSelfTurn, kp_m, ki_m, kd_m);
            break;
        case 'Y':
            apply_pid_milli(m->PidYaw, kp_m, ki_m, kd_m);
            break;
        case 'S':
            apply_pid_milli(m->Left, kp_m, ki_m, kd_m);
            apply_pid_milli(m->Right, kp_m, ki_m, kd_m);
            break;
        case 'L':
            apply_pid_milli(m->Left, kp_m, ki_m, kd_m);
            break;
        case 'R':
            apply_pid_milli(m->Right, kp_m, ki_m, kd_m);
            break;
        case 'Q':
            break;
        default:
            return;
    }
    cfg_ack = (uint16_t)id;
    cfg_burst = 3U;
}

static void poll_lora_rx(const Car_t *car)    /* 非阻塞轮询 PA9 反向通道，解析在线调参指令。 */
{
    uint8_t buf[16];
    uint16_t n = LoRa_Read(buf, sizeof(buf));
    for (uint16_t i = 0U; i < n; ++i) {
        char c = (char)buf[i];
        if (c == '\r' || c == '\n') {
            if (cmd_len > 0U) {
                handle_cfg_line(cmd_buf, cmd_len, car);
                cmd_len = 0U;
            }
        } else if (cmd_len < sizeof(cmd_buf)) {
            cmd_buf[cmd_len++] = c;
        } else {
            cmd_len = 0U;                     /* 超长杂讯整行丢弃，等待下次换行重同步。 */
        }
    }
}

static void poll_uart0(uint32_t now)          /* 每轮主循环读取接收队列，不受上报周期限制。 */
{                                             /* 限制单轮解析帧数，给小车控制任务留出时间。 */
    uint8_t len;                              /* 原协议的长度字段只计算有效载荷。 */
    uint8_t *raw = latest_rx.bytes;           /* 前三个位置留给帧头和长度。 */
    for (unsigned i = 0; i < 8U; ++i) {       /* 连续到达多帧时保留最新有效帧。 */
        if (frame_parse(raw + 3U, &len) != 0U) { /* 半帧留在解析器，坏帧不会覆盖快照。 */
            break;                            /* 队列中已没有可交付的完整帧。 */
        }                                     /* 以下还原解析器已经验证过的协议字节。 */
        raw[0] = FRAME_HEAD1;                 /* 第一帧头为 AA。 */
        raw[1] = FRAME_HEAD2;                 /* 第二帧头为 55。 */
        raw[2] = len;                         /* 载荷可以为空。 */
        uint8_t sum = 0U;                     /* 帧校验为载荷各字节之和的低八位。 */
        for (unsigned j = 0; j < len; ++j) {  /* 载荷从第四个字节开始。 */
            sum = (uint8_t)(sum + raw[3U + j]); /* 按原协议恢复已验证的校验和。 */
        }                                     /* 后面两个字节是固定帧尾。 */
        raw[3U + len] = sum;                  /* 保留原始二进制校验值。 */
        raw[4U + len] = FRAME_TAIL1;          /* 第一帧尾为 BB。 */
        raw[5U + len] = FRAME_TAIL2;          /* 第二帧尾为 CC。 */
        latest_rx.size = (uint16_t)(len + 6U); /* 最长 261 字节，不能用八位长度。 */
        latest_rx.ms = now;                   /* 重复上报时保留最初的接收时间。 */
        ++latest_rx.number;                   /* 即使两帧内容相同也单独计数。 */
    }                                         /* 超过本轮上限的字节留至下一轮。 */
}                                             /* 无需再次读取硬件接收寄存器。 */

static int append_uart0(int length, uint16_t *next) /* 用本次状态帧剩余空间携带 UART3 数据。 */
{                                             /* 原始帧按字节切分，每个字节编码成两个十六进制字符。 */
    static const char hex[] = "0123456789ABCDEF"; /* 避免为每个字节单独调用格式化函数。 */
    if (rx_offset == 0U) {                    /* 上一帧已经传完，可选取新快照。 */
        if (latest_rx.size == 0U) return length; /* 尚无数据时只发送车辆状态。 */
        sending_rx = latest_rx;               /* 即使没有新帧也保留原帧号与时间供重连查看。 */
    }                                         /* 非零偏移量继续使用同一份快照。 */
    int prefix = snprintf(line + length, sizeof(line) - (size_t)length, /* 追加分片定位信息。 */
        " U=%lu,%lu,%u,", (unsigned long)sending_rx.number, /* 车端接收帧号。 */
        (unsigned long)sending_rx.ms, (unsigned)rx_offset); /* 接收时间及原始字节偏移。 */
    if (prefix <= 0 || (size_t)prefix + (size_t)length + 7U > LORA_TX_CAPACITY) { /* 预留一字节数据和行尾。 */
        return length;                        /* 空间不足时保留整车数据，下一次重试。 */
    }                                         /* 此时至少可附带一个完整字节。 */
    length += prefix;                         /* 移到十六进制数据起点。 */
    uint16_t pos = rx_offset;                 /* 先计算本片结束位置，发送成功后才生效。 */
    while (pos < sending_rx.size && (size_t)length + 7U <= LORA_TX_CAPACITY) { /* 留出校验和换行。 */
        uint8_t byte = sending_rx.bytes[pos++]; /* 取出原始帧的下一个字节。 */
        line[length++] = hex[byte >> 4];      /* 高四位在前。 */
        line[length++] = hex[byte & 15U];     /* 低四位在后。 */
    }                                         /* 最后一片允许短于前面的分片。 */
    *next = pos == sending_rx.size ? 0U : pos; /* 整帧传完后允许切换到新数据。 */
    return length;                            /* 返回包含串口数据的正文长度。 */
}                                             /* 最终校验覆盖整车和串口两部分。 */

static int rounded(float value)               /* 将测量值四舍五入，避免引入浮点格式化库。 */
{                                             /* 先排除异常值，防止转换整数时越界。 */
    if (!(value >= -1.0e7f && value <= 1.0e7f)) { /* 非数值和超出合理范围的读数都无法通过。 */
        return 0;                             /* 沿用原协议的异常读数占位值。 */
    }                                         /* 正常读数保留正负方向。 */
    return (int)(value < 0.0f ? value - 0.5f : value + 0.5f); /* 先按符号补半个单位再取整。 */
}                                             /* 返回串口文本需要的整数。 */

static float peek_gray_error(const GraySensor_t *g) /* 无副作用地读取当前灰度等效转向偏差。 */
{
    static const float weights[8] = {
        30.0f, 15.0f, 5.0f, 1.0f, -1.0f, -5.0f, -15.0f, -30.0f
    };
    float sum = 0.0f;
    uint8_t count = 0U;
    for (unsigned i = 0U; i < 8U; ++i) {
        if ((g->BinaryData & (1U << i)) == 0U) {
            sum += weights[i];
            ++count;
        }
    }
    return count == 0U ? g->last_turn_angle : (sum / (float)count);
}

static uint8_t active_outer_loop(const Task_t *task) /* 判断当前生效的外环：0 待机，1 灰度巡线，2 航向保持。 */
{
    if (!task->Carstartflag || task->StartDelayTicks > 0) {
        return 0U;
    }
    if (task->TaskFlag >= 2 && task->TaskFlag <= 4 &&
        (task->TaskState == 3 || task->TaskState == 5)) {
        return 1U;
    }
    if (task->TaskFlag >= 1 && task->TaskFlag <= 4 &&
        (task->TaskState == 1 || task->TaskState == 2 || task->TaskState == 4)) {
        return 2U;
    }
    return 0U;
}

static uint16_t format_status(const Car_t *car, uint8_t imu_status, /* 整车数据与 IMU 自检结果。 */
                              uint16_t seq, uint32_t now, uint16_t *next, bool *sent_k)
{                                             /* 仅拼装一帧，不在这里发送。 */
    const Task_t *task = car->task;           /* 读取当前任务和阶段。 */
    const Motors_t *motors = car->Motors;     /* 读取编码器、电机输出和内外环 PID 状态。 */
    uint16_t duty_left, duty_right;           /* 占空比以千分数发送，避免浮点格式化。 */
    PWM_GetDutyPermille(&duty_left, &duty_right); /* 从电机驱动获取同一时刻两路占空比。 */
    const char *mode = !task->Carstartflag ? "STOP" : /* 未启动时显示停车或待机。 */
                       (task->StartDelayTicks > 0 ? "WAIT" : "RUN"); /* 区分倒计时和行驶。 */

    uint8_t loop = active_outer_loop(task);
    const Pid_t *outer = (loop == 1U) ? motors->PidSelfTurn :
                         (loop == 2U) ? motors->PidYaw : NULL;
    int err10 = (loop == 1U && outer) ? rounded(outer->fdb * 10.0f) :
                (loop == 2U && outer) ? rounded(outer->fdb * (1800.0f / PI)) :
                rounded(peek_gray_error(car->GraySensor_t) * 10.0f);
    int p10 = outer ? rounded(outer->Pout * 10.0f) : 0;
    int d10 = outer ? rounded(outer->Dout * 10.0f) : 0;
    int gz10 = (imu_status == 0U) ? rounded(ICM42688.Gyro[2] * (1800.0f / PI)) : 0;
    int spl = (motors->MotorLeft && motors->MotorLeft->Output < 0) ? -(int)duty_left : (int)duty_left;
    int spr = (motors->MotorRight && motors->MotorRight->Output < 0) ? -(int)duty_right : (int)duty_right;
    int tl10 = motors->MotorLeft ? rounded(motors->MotorLeft->ExpectOutput * 10.0f) : 0;
    int tr10 = motors->MotorRight ? rounded(motors->MotorRight->ExpectOutput * 10.0f) : 0;

    int length = snprintf(line, sizeof(line), /* 保持电脑端原有字段顺序，并在末尾追加高精度诊断段 D=。 */
        "CAR n=%u ms=%lu T=%d S=%d lap=%d %s L=%d R=%d yaw=%d gray=%02X imu=%u"
        " XL=%d XR=%d PL=%u PR=%u A=%d,%d,%d"
        " D=%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
        (unsigned)seq, (unsigned long)now, task->TaskFlag, task->TaskState,
        task->LapCount, mode,
        rounded(motors->EncoderLeft->V),
        rounded(motors->EncoderRight->V),
        rounded(car->IMU->YawTotalAngle * (180.0f / PI)),
        (unsigned)car->GraySensor_t->BinaryData, (unsigned)imu_status,
        rounded(motors->EncoderLeft->X * 10.0f),
        rounded(motors->EncoderRight->X * 10.0f),
        (unsigned)duty_left, (unsigned)duty_right,
        rounded(car->IMU->Roll * (1800.0f / PI)),
        rounded(car->IMU->Pitch * (1800.0f / PI)),
        rounded(car->IMU->Yaw * (1800.0f / PI)),
        (unsigned)loop,
        rounded(motors->EncoderLeft->V * 10.0f),
        rounded(motors->EncoderRight->V * 10.0f),
        tl10, tr10, err10, p10, d10, gz10, spl, spr);

    if (length <= 0 || (size_t)length + 6U > sizeof(line)) { /* 为星号、校验值、回车换行和结束符留位。 */
        return 0U;                            /* 丢弃格式化失败或被截断的帧。 */
    }                                         /* 只对完整正文计算校验。 */

    *sent_k = false;
    if ((cfg_burst > 0U || (seq % 12U) == 0U) &&
        motors->PidSelfTurn && motors->PidYaw && motors->Left) {
        int klen = snprintf(line + length, sizeof(line) - (size_t)length,
            " K=%u,%d,%d,%d,%d,%d,%d,%d,%d,%d",
            (unsigned)cfg_ack,
            rounded(motors->PidSelfTurn->Kp * 1000.0f),
            rounded(motors->PidSelfTurn->Ki * 1000.0f),
            rounded(motors->PidSelfTurn->Kd * 1000.0f),
            rounded(motors->PidYaw->Kp * 1000.0f),
            rounded(motors->PidYaw->Ki * 1000.0f),
            rounded(motors->PidYaw->Kd * 1000.0f),
            rounded(motors->Left->Kp * 1000.0f),
            rounded(motors->Left->Ki * 1000.0f),
            rounded(motors->Left->Kd * 1000.0f));
        if (klen > 0 && (size_t)(length + klen) + 6U <= sizeof(line)) {
            length += klen;
            *sent_k = true;
        } else {
            line[length] = '\0';              /* 空间不足时撤回截断写入，留待下一帧发送。 */
        }
    }

    uint8_t sum = 0U;                         /* 异或校验从零开始。 */
    length = append_uart0(length, next);      /* 优先保留整车与诊断信息，再按余量填充接收帧。 */
    for (int i = 0; i < length; ++i) {        /* 覆盖首字符至星号前的所有字节。 */
        sum ^= (uint8_t)line[i];             /* 将当前字节并入校验值。 */
    }                                         /* 校验值和换行符本身不参与校验。 */
    int suffix = snprintf(line + length, sizeof(line) - (size_t)length, /* 从正文末尾继续写入。 */
                          "*%02X\r\n", (unsigned)sum); /* 追加两位十六进制校验码及回车换行。 */
    return suffix == 5 ? (uint16_t)(length + 5) : 0U; /* 返回有效字节数，不发送字符串结束符。 */
}                                             /* 组帧失败时长度为零。 */

void LoRaStatus_Task(const Car_t *car, uint8_t imu_status) /* 主循环周期性提交整车快照。 */
{                                             /* 采样时序独立于 UART 发送进度。 */
    static uint32_t last_ms;                  /* 记录上次采样时刻。 */
    static uint16_t seq;                      /* 已提交的帧号按 16 位自然回绕。 */
    poll_lora_rx(car);                        /* 每轮主循环非阻塞处理反向在线调参指令。 */
    if (LORA_STATUS_PERIOD_MS == 0U) {        /* 配置为零时关闭自动上报。 */
        return;                               /* 不采样，也不向驱动提交数据。 */
    }                                         /* 启用后按毫秒计时。 */
    uint32_t now = get_systick_ms();          /* 每次检查只读取一次时钟。 */
    poll_uart0(now);                          /* 先处理 UART_0_INST，即使还没到发送时刻。 */
    if (now - last_ms < LORA_STATUS_PERIOD_MS) { /* 无符号减法兼容毫秒计数回绕。 */
        return;                               /* 尚未到下一个上报时刻。 */
    }                                         /* 到期后只采集最新状态，不补发历史数据。 */
    last_ms = now;                            /* 更新采样时刻，避免忙时连续重复组帧。 */
    if (!car || !car->task || !car->IMU || !car->GraySensor_t || /* 检查任务和传感器是否已初始化。 */
        !car->Motors || !car->Motors->EncoderLeft || !car->Motors->EncoderRight) { /* 检查两侧编码器。 */
        return;                               /* 缺少任何必需数据都跳过本次采样。 */
    }                                         /* 数据完整后才读取字段。 */
    uint16_t next = rx_offset;                /* 驱动忙时保留未发送的分片位置。 */
    bool sent_k = false;
    uint16_t length = format_status(car, imu_status, seq, now, &next, &sent_k);
    if (length > 0U && LoRa_Send((const uint8_t *)line, length)) { /* 只提交完整帧，忙时跳过本次采样。 */
        rx_offset = next;                     /* 只有完整提交后才推进到下一片。 */
        ++seq;                                /* 只有驱动接收成功才递增帧号。 */
        if (sent_k && cfg_burst > 0U) {
            --cfg_burst;
        }
    }                                         /* 串口的后续发送由 LoRa_Process 负责。 */
}                                             /* 返回主循环继续执行其他任务。 */
