#include "lora_status.h"
#include "app_config.h"
#include "Delay.h"
#include "ti_msp_dl_config.h"
#include <stdio.h>

/* SysConfig 的 UART_3 对应硬件 UART1，UART_0 留给通用协议。 */
static char line[128];

static int rounded(float value)
{
    /* 避免异常传感器读数导致浮点转整数越界。 */
    if (!(value >= -1.0e7f && value <= 1.0e7f)) {
        return 0;
    }
    return (int)(value < 0.0f ? value - 0.5f : value + 0.5f);
}

static uint32_t format_status(const Car_t *car, uint8_t imu_status,
                              uint16_t seq, uint32_t now)
{
    const Task_t *task = car->task;
    const char *mode = !task->Carstartflag ? "STOP" :
                       (task->StartDelayTicks > 0 ? "WAIT" : "RUN");
    int length = snprintf(line, sizeof(line),
        "CAR n=%u ms=%lu T=%d S=%d lap=%d %s L=%d R=%d yaw=%d gray=%02X imu=%u",
        (unsigned)seq, (unsigned long)now, task->TaskFlag, task->TaskState,
        task->LapCount, mode, rounded(car->Motors->EncoderLeft->V),
        rounded(car->Motors->EncoderRight->V),
        rounded(car->IMU->YawTotalAngle * (180.0f / PI)),
        (unsigned)car->GraySensor_t->BinaryData, (unsigned)imu_status);

    /* 校验范围为 CAR 起至星号前的所有 ASCII 字节。 */
    if (length <= 0 || (size_t)length + 6U > sizeof(line)) {
        return 0U;
    }
    uint8_t sum = 0U;
    for (int i = 0; i < length; ++i) {
        sum ^= (uint8_t)line[i];
    }
    int suffix = snprintf(line + length, sizeof(line) - (size_t)length,
                          "*%02X\r\n", (unsigned)sum);
    return suffix == 5 ? (uint32_t)length + 5U : 0U;
}

void LoRaStatus_Task(const Car_t *car, uint8_t imu_status)
{
    static uint32_t last_ms;
    static uint16_t seq;
    static uint32_t length;
    static uint32_t sent;

    if (LORA_STATUS_PERIOD_MS == 0U) {
        return;
    }
    if (sent == length) {
        uint32_t now = get_systick_ms();
        if (now - last_ms < LORA_STATUS_PERIOD_MS) {
            return;
        }
        last_ms = now;
        if (!car || !car->task || !car->IMU || !car->GraySensor_t ||
            !car->Motors || !car->Motors->EncoderLeft || !car->Motors->EncoderRight) {
            return;
        }
        length = format_status(car, imu_status, seq, now);
        sent = 0U;
        if (length == 0U) {
            return;
        }
        ++seq;
    }

    /* 只写当前可用的发送空间，余下字节下轮继续，不阻塞 50 Hz 控制。 */
    sent += DL_UART_Main_fillTXFIFO(UART_3_INST,
                                    (const uint8_t *)line + sent, length - sent);
}
