#include "lora_status.h"                      /* 引入整车状态和上报任务声明。 */
#include "app_config.h"                       /* 读取上报间隔与圆周率常量。 */
#include "Delay.h"                            /* 获取系统启动后的毫秒计数。 */
#include "lora.h"                             /* 通过底层驱动提交数据，应用层不操作 UART。 */
#include "motor.h"                            /* 读取已写入电机定时器的两路 PWM 占空比。 */
#include <stdio.h>                            /* 使用有长度限制的 snprintf 组帧。 */

static char line[LORA_TX_CAPACITY + 1U];       /* 预留完整透传帧和文本结束符的空间。 */

static int rounded(float value)               /* 将测量值四舍五入，避免引入浮点格式化库。 */
{                                             /* 先排除异常值，防止转换整数时越界。 */
    if (!(value >= -1.0e7f && value <= 1.0e7f)) { /* 非数值和超出合理范围的读数都无法通过。 */
        return 0;                             /* 沿用原协议的异常读数占位值。 */
    }                                         /* 正常读数保留正负方向。 */
    return (int)(value < 0.0f ? value - 0.5f : value + 0.5f); /* 先按符号补半个单位再取整。 */
}                                             /* 返回串口文本需要的整数。 */

static uint16_t format_status(const Car_t *car, uint8_t imu_status, /* 整车数据与 IMU 自检结果。 */
                              uint16_t seq, uint32_t now)          /* 本帧序号与采样时间。 */
{                                             /* 仅拼装一帧，不在这里发送。 */
    const Task_t *task = car->task;           /* 读取当前任务和阶段。 */
    uint16_t duty_left, duty_right;           /* 占空比以千分数发送，避免浮点格式化。 */
    PWM_GetDutyPermille(&duty_left, &duty_right); /* 从电机驱动获取同一时刻两路占空比。 */
    const char *mode = !task->Carstartflag ? "STOP" : /* 未启动时显示停车或待机。 */
                       (task->StartDelayTicks > 0 ? "WAIT" : "RUN"); /* 区分倒计时和行驶。 */
    int length = snprintf(line, sizeof(line), /* 保持电脑端已使用的字段顺序。 */
        "CAR n=%u ms=%lu T=%d S=%d lap=%d %s L=%d R=%d yaw=%d gray=%02X imu=%u" /* 保留原有字段。 */
        " XL=%d XR=%d PL=%u PR=%u",            /* 追加两路分段位移和两路占空比。 */
        (unsigned)seq, (unsigned long)now, task->TaskFlag, task->TaskState, /* 帧号、时间、任务和阶段。 */
        task->LapCount, mode,                 /* 当前圈数与运行状态。 */
        rounded(car->Motors->EncoderLeft->V), /* 左轮线速度，单位厘米每秒。 */
        rounded(car->Motors->EncoderRight->V), /* 右轮线速度，单位厘米每秒。 */
        rounded(car->IMU->YawTotalAngle * (180.0f / PI)), /* 累计偏航角由弧度换算为度。 */
        (unsigned)car->GraySensor_t->BinaryData, (unsigned)imu_status, /* 灰度掩码与自检码。 */
        rounded(car->Motors->EncoderLeft->X * 10.0f),  /* 左轮分段位移由厘米转为毫米。 */
        rounded(car->Motors->EncoderRight->X * 10.0f), /* 右轮分段位移保留正负方向。 */
        (unsigned)duty_left, (unsigned)duty_right);    /* 取值 0～1000，对应 0～100%。 */

    if (length <= 0 || (size_t)length + 6U > sizeof(line)) { /* 为星号、校验值、回车换行和结束符留位。 */
        return 0U;                            /* 丢弃格式化失败或被截断的帧。 */
    }                                         /* 只对完整正文计算校验。 */
    uint8_t sum = 0U;                         /* 异或校验从零开始。 */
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
    if (LORA_STATUS_PERIOD_MS == 0U) {        /* 配置为零时关闭自动上报。 */
        return;                               /* 不采样，也不向驱动提交数据。 */
    }                                         /* 启用后按毫秒计时。 */
    uint32_t now = get_systick_ms();          /* 每次检查只读取一次时钟。 */
    if (now - last_ms < LORA_STATUS_PERIOD_MS) { /* 无符号减法兼容毫秒计数回绕。 */
        return;                               /* 尚未到下一个上报时刻。 */
    }                                         /* 到期后只采集最新状态，不补发历史数据。 */
    last_ms = now;                            /* 更新采样时刻，避免忙时连续重复组帧。 */
    if (!car || !car->task || !car->IMU || !car->GraySensor_t || /* 检查任务和传感器是否已初始化。 */
        !car->Motors || !car->Motors->EncoderLeft || !car->Motors->EncoderRight) { /* 检查两侧编码器。 */
        return;                               /* 缺少任何必需数据都跳过本次采样。 */
    }                                         /* 数据完整后才读取字段。 */
    uint16_t length = format_status(car, imu_status, seq, now); /* 生成与监视器匹配的文本帧。 */
    if (length > 0U && LoRa_Send((const uint8_t *)line, length)) { /* 只提交完整帧，忙时跳过本次采样。 */
        ++seq;                                /* 只有驱动接收成功才递增帧号。 */
    }                                         /* 串口的后续发送由 LoRa_Process 负责。 */
}                                             /* 返回主循环继续执行其他任务。 */
