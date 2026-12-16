#ifndef LORA_STATUS_H                                    /* 避免上报接口被重复声明。 */
#define LORA_STATUS_H                                    /* 标记当前头文件已包含。 */

#include "databyte.h"                                     /* 引入整车状态结构和整数类型。 */

void LoRaStatus_Task(const Car_t *car, uint8_t imu_status); /* 按周期采集状态并提交给 LoRa 驱动。 */

#endif                                                    /* 结束状态上报接口声明。 */
