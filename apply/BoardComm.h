#ifndef BOARD_COMM_H                                   /* 防止板间通信协议重复声明。 */
#define BOARD_COMM_H                                   /* 标记本头文件已加载。 */

#include <stdbool.h>                                   /* 用布尔值返回整帧入队结果。 */
#include "databyte.h"                                  /* 使用整车、编码器以及固定宽度整数类型。 */

#define BOARD_MOTION_SIZE 18U                          /* 三个有符号速度和三个位移的线上数据长度。 */
#define BOARD_DETECTION_MAX 248U                       /* 长度字节最多表示 255，扣除指令、序号和时间共 7 字节。 */

typedef enum {                                         /* UART2 板间协议的指令码。 */
    BOARD_CMD_MOTION = 0x10,                           /* 固定格式的整车及左右轮运动数据。 */
    BOARD_CMD_DETECTION = 0x11                         /* 保留给用户自定义检测数据，按原字节传输。 */
} BoardCmd_t;                                          /* 指令码在线上只占一个字节。 */

typedef struct {                                       /* 运动数据快照，按字段编码，不直接发送结构体内存。 */
    int16_t speed_mm_s;                                /* 小车中心速度，单位毫米每秒。 */
    int16_t left_speed_mm_s;                           /* 左轮速度，反转为负。 */
    int16_t right_speed_mm_s;                          /* 右轮速度，反转为负。 */
    int32_t displacement_mm;                           /* 小车中心分段位移，单位毫米。 */
    int32_t left_displacement_mm;                      /* 左轮分段位移，倒车时减小。 */
    int32_t right_displacement_mm;                     /* 右轮分段位移，随编码器清零。 */
} BoardMotion_t;                                       /* 接收端按协议偏移读取，不能依赖结构体对齐。 */

/* 所有接口均在主循环调用，发送前先初始化 UART2。 */
void BoardComm_Task(const Car_t *car);                  /* 在每次 50 Hz 控制任务完成后调用。 */
bool BoardComm_SendMotion(const BoardMotion_t *motion); /* 手动提交一份运动数据。 */
bool BoardComm_SendDetection(const uint8_t *data, uint16_t len); /* 按需发送 1 至 248 字节的自定义内容。 */
uint32_t BoardComm_GetDropCount(void);                  /* 查询本地因发送失败丢弃的完整帧数。 */

#endif                                                 /* 结束板间通信协议声明。 */
