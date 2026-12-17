#include "BoardComm.h"                                 /* 引入板间协议结构和接口。 */
#include "app_config.h"                                /* 读取运动数据自动上报分频。 */
#include "Delay.h"                                     /* 获取上电毫秒计数。 */
#include "send.h"                                      /* UART2 负责环形缓冲和中断发送。 */
#include <math.h>                                      /* 拒绝非有限的编码器读数。 */
#include <string.h>                                    /* 原样复制自定义二进制数据。 */

/* AA 55 | LEN | CMD | SEQ 两字节 | MS 四字节 | DATA | SUM | BB CC */
#define DATA_OFFSET 10U                                /* 从整帧第零字节起计算的数据区偏移。 */
#define FRAME_OVERHEAD (DATA_OFFSET + 3U)              /* 包括数据前缀、累加和与两字节帧尾。 */
#if BOARD_DETECTION_MAX + FRAME_OVERHEAD > UART2_TX_CAPACITY /* 发送缓冲必须能容纳最长协议帧。 */
#error "UART2 单次发送容量不足以容纳检测数据帧"          /* 配置错误时停止构建。 */
#endif                                                 /* 结束容量检查。 */

static uint8_t frame[BOARD_DETECTION_MAX + FRAME_OVERHEAD]; /* 主循环共享组帧区，入队后可立即复用。 */
static uint16_t sequence;                              /* 两类帧共用发送序号，自然回绕。 */
static uint32_t dropped;                               /* 记录驱动拒绝提交的次数。 */

static void put16(uint8_t *out, uint16_t value)        /* 将十六位字段按小端序写入。 */
{                                                      /* 显式编码不要求地址对齐。 */
    out[0] = (uint8_t)value;                           /* 先写低八位。 */
    out[1] = (uint8_t)(value >> 8);                    /* 再写高八位。 */
}                                                      /* 保留有符号字段转换后的补码。 */

static void put32(uint8_t *out, uint32_t value)        /* 将三十二位字段按小端序写入。 */
{                                                      /* 复用十六位编码函数。 */
    put16(out, (uint16_t)value);                       /* 先写低十六位。 */
    put16(out + 2U, (uint16_t)(value >> 16));         /* 再写高十六位。 */
}                                                      /* 时间戳与位移使用同一字节顺序。 */

static bool submit(BoardCmd_t cmd, uint16_t size)      /* 为已填好的数据区添加公共帧头和帧尾。 */
{                                                      /* 两个调用入口都已限制数据长度。 */
    frame[0] = FRAME_HEAD1;                            /* 第一帧头为 AA。 */
    frame[1] = FRAME_HEAD2;                            /* 第二帧头为 55。 */
    frame[2] = (uint8_t)(7U + size);                   /* 长度包含指令、序号、时间和业务数据。 */
    frame[3] = (uint8_t)cmd;                           /* 用指令码区分运动和自定义检测。 */
    put16(frame + 4U, sequence++);                     /* 提交失败也占用序号，便于接收端发现漏帧。 */
    put32(frame + 6U, get_systick_ms());               /* 记录本帧组装时的车端毫秒数。 */
    uint16_t end = DATA_OFFSET + size;                 /* 累加校验字节紧跟数据区。 */
    uint8_t sum = 0U;                                 /* 校验规则与工程现有串口协议一致。 */
    for (uint16_t i = 3U; i < end; ++i) {              /* 从 CMD 开始累加到数据区末字节。 */
        sum = (uint8_t)(sum + frame[i]);               /* 每次只保留低八位。 */
    }                                                  /* 帧头和长度不参与校验。 */
    frame[end] = sum;                                  /* 写入累加和。 */
    frame[end + 1U] = FRAME_TAIL1;                     /* 第一帧尾为 BB。 */
    frame[end + 2U] = FRAME_TAIL2;                     /* 第二帧尾为 CC。 */
    if (!UART2_Send(frame, size + FRAME_OVERHEAD)) {   /* 只有空间足够时才整帧入队。 */
        ++dropped;                                    /* 记录本地丢帧，不在主循环中等待。 */
        return false;                                 /* 检测数据调用方可自行决定是否重试。 */
    }                                                  /* 发送中断负责后续传输。 */
    return true;                                       /* 成功只代表入队，不代表副板已经接收。 */
}                                                      /* 组帧区可以用于下一帧。 */

bool BoardComm_SendMotion(const BoardMotion_t *motion) /* 提交整车和两轮在同一时刻的读数。 */
{                                                      /* 按固定偏移编码，避免直接传输填充字节。 */
    if (!motion) return false;                         /* 空指针不占用发送序号。 */
    uint8_t *data = frame + DATA_OFFSET;               /* 跳过公共帧头。 */
    put16(data, (uint16_t)motion->speed_mm_s);         /* 数据区第 0 至 1 字节为中心速度。 */
    put16(data + 2U, (uint16_t)motion->left_speed_mm_s); /* 第 2 至 3 字节为左轮速度。 */
    put16(data + 4U, (uint16_t)motion->right_speed_mm_s); /* 第 4 至 5 字节为右轮速度。 */
    put32(data + 6U, (uint32_t)motion->displacement_mm); /* 第 6 至 9 字节为中心位移。 */
    put32(data + 10U, (uint32_t)motion->left_displacement_mm); /* 第 10 至 13 字节为左轮位移。 */
    put32(data + 14U, (uint32_t)motion->right_displacement_mm); /* 第 14 至 17 字节为右轮位移。 */
    return submit(BOARD_CMD_MOTION, BOARD_MOTION_SIZE); /* 运动帧总长 31 字节。 */
}                                                      /* 不额外读取传感器。 */

bool BoardComm_SendDetection(const uint8_t *data, uint16_t len) /* 由业务代码决定内容和发送时机。 */
{                                                      /* 允许数据中包含零字节、帧头或帧尾。 */
    if (!data || !len || len > BOARD_DETECTION_MAX) return false; /* 无效数据不会进入队列。 */
    memcpy(frame + DATA_OFFSET, data, len);            /* 不解释检测结果，不预设具体传感器。 */
    return submit(BOARD_CMD_DETECTION, len);           /* 与运动帧共用序号、时间戳和校验。 */
}                                                      /* 默认不会主动发送检测帧。 */

uint32_t BoardComm_GetDropCount(void)                  /* 供调试器或上层查看本地提交失败次数。 */
{                                                      /* 读取不会清除计数。 */
    return dropped;                                    /* 不包含线路或副板侧丢失的帧。 */
}                                                      /* 计数器上电清零。 */

static int32_t to_mm(float cm)                         /* 厘米或厘米每秒换算为毫米或毫米每秒。 */
{                                                      /* 输入来自已经检查过的编码器数据。 */
    float mm = cm * 10.0f;                             /* 保留 0.1 厘米的分辨率。 */
    if (mm >= (float)INT32_MAX) return INT32_MAX;      /* 限制正向溢出。 */
    if (mm <= (float)INT32_MIN) return INT32_MIN;      /* 限制反向溢出。 */
    return (int32_t)(mm + (mm < 0.0f ? -0.5f : 0.5f)); /* 正负数均按最近整数舍入。 */
}                                                      /* 不调用浮点格式化函数。 */

static int16_t speed_mm_s(float cm_s)                  /* 速度字段使用有符号十六位整数。 */
{                                                      /* 先换算再限幅，防止截断导致方向反转。 */
    int32_t speed = to_mm(cm_s);                       /* 从厘米每秒换算到毫米每秒。 */
    if (speed > INT16_MAX) return INT16_MAX;           /* 正向速度上限。 */
    if (speed < INT16_MIN) return INT16_MIN;           /* 反向速度下限。 */
    return (int16_t)speed;                             /* 正常范围内保留速度方向。 */
}                                                      /* 完成速度换算。 */

void BoardComm_Task(const Car_t *car)                   /* 每次完成 50 Hz 控制任务后调用一次。 */
{                                                      /* 沿用控制周期，不另占硬件定时器。 */
    static uint32_t ticks;                             /* 记录距上一次运动上报的控制周期数。 */
    if (BOARD_COMM_DIVIDER == 0U) return;              /* 关闭自动上报仍允许手动发送。 */
    if (++ticks < BOARD_COMM_DIVIDER) return;          /* 未达到分频周期时直接返回。 */
    ticks = 0U;                                        /* 到期只发最新状态，不补发积压的采样。 */
    if (!car || !car->Motors) return;                  /* 整车和电机必须已经初始化。 */
    const Encoder_t *left = car->Motors->EncoderLeft;  /* 左轮编码器的最新测量。 */
    const Encoder_t *right = car->Motors->EncoderRight; /* 右轮编码器的最新测量。 */
    if (!left || !right) return;                       /* 任一编码器缺失时跳过该帧。 */
    if (!isfinite(left->V) || !isfinite(right->V) ||   /* 避免非有限的速度参与整数换算。 */
        !isfinite(left->X) || !isfinite(right->X)) return; /* 位移异常时也跳过本次采样。 */
    BoardMotion_t motion;                              /* 保存当前控制周期的运动快照。 */
    motion.speed_mm_s = speed_mm_s((left->V + right->V) * 0.5f); /* 中心速度取两轮速度的平均值。 */
    motion.left_speed_mm_s = speed_mm_s(left->V);      /* 左轮实测速度。 */
    motion.right_speed_mm_s = speed_mm_s(right->V);    /* 右轮实测速度。 */
    motion.displacement_mm = to_mm((left->X + right->X) * 0.5f); /* 中心位移取两轮分段位移的平均值。 */
    motion.left_displacement_mm = to_mm(left->X);      /* 左轮自上次清零后的位移。 */
    motion.right_displacement_mm = to_mm(right->X);    /* 右轮自上次清零后的位移。 */
    (void)BoardComm_SendMotion(&motion);               /* 排队失败时已计数，下一周期采集新数据。 */
}                                                      /* 不等待副板响应。 */
