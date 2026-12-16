#ifndef LORA_STATUS_H
#define LORA_STATUS_H

#include "databyte.h"

/* 在主循环每轮调用，仅向硬件 UART1 发送小车状态。 */
void LoRaStatus_Task(const Car_t *car, uint8_t imu_status);

#endif
