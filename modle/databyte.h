#ifndef __DATABYTE_H
#define __DATABYTE_H


#include <stdint.h>

/* 基础整数类型别名 */
typedef signed char int8;            /* 有符号 8 位整数 */
typedef unsigned char _u8;           /* 无符号 8 位整数，兼容旧代码别名 */
typedef unsigned char u8;            /* 无符号 8 位整数 */
typedef unsigned char uint8;         /* 无符号 8 位整数 */
typedef unsigned char byte;          /* 字节数据 */

typedef signed short int int16;      /* 有符号 16 位整数 */
typedef unsigned short int uint16;   /* 无符号 16 位整数 */
typedef unsigned short int _u16;     /* 无符号 16 位整数，兼容旧代码别名 */
typedef unsigned short int u16;      /* 无符号 16 位整数 */

typedef unsigned long int _u32;      /* 无符号 32 位整数，兼容旧代码别名 */
typedef unsigned long int u32;       /* 无符号 32 位整数 */
typedef float fp32;                  /* 32 位浮点数 */
typedef double fp64;                 /* 64 位浮点数 */

#define ABS(X) (((X) > 0) ? (X) : -(X))          /* 取绝对值 */
#define MAX(a, b) (((a) > (b)) ? (a) : (b))      /* 取较大值 */
#define MIN(a, b) (((a) > (b)) ? (b) : (a))      /* 取较小值 */

#define SPEED_RECORD_NUM 5                       /* 电机速度历史记录长度 */
#define RING_BUF_SIZE 1024                       /* 单个串口环形队列的容量，读写指针间预留一字节。 */
#define FRAME_HEAD1 0xAA                         /* 串口数据帧帧头字节 1 */
#define FRAME_HEAD2 0x55                         /* 串口数据帧帧头字节 2 */
#define FRAME_TAIL1 0xBB                         /* 串口数据帧帧尾字节 1 */
#define FRAME_TAIL2 0xCC                         /* 串口数据帧帧尾字节 2 */
#define MAX_DATA_LEN 256                         /* 串口数据帧最大有效数据长度 */

typedef enum {                                      /* 软件用途必须与模块实际的 MD0 电平一致。 */
    LORA_PORT_OFF = 0,                              /* 上电后驱动尚未初始化，不接受收发请求。 */
    LORA_PORT_DATA,                                 /* MD0 为低电平时使用串口透传。 */
    LORA_PORT_AT                                    /* MD0 为高电平时使用 AT 配置指令。 */
} LoRaPortMode;                                     /* 这里区分串口用途，不修改模块的无线工作模式。 */

#define VOFA_CMD_FRAME_SIZE 11                   /* VOFA+ 速度环滑钮指令的固定字节数。 */

/* VOFA+ 调参目标 */
typedef enum {
    VOFA_PID_LEFT  = 'L',//左轮速度环
    VOFA_PID_RIGHT = 'R',//右轮速度环
    VOFA_PID_SPEED = 'S',//左右轮速度环
    VOFA_PID_TURN  = 'T',//灰度巡线转向环
    VOFA_PID_YAW   = 'Y' //航向保持转向环
} VofaPidTarget_t;

typedef enum {
    VOFA_PARAM_KP = 'P',//kp
    VOFA_PARAM_KI = 'I',//ki
    VOFA_PARAM_KD = 'D'//kd
} VofaPidParam_t;

typedef enum {                                   /* 滑钮数值的应用方式。 */
    VOFA_DIRECT   = '1',                         /* 直接设定参数。 */
    VOFA_INCREASE = '2',                         /* 在当前参数上增加。 */
    VOFA_DECREASE = '3'                          /* 从当前参数中减去。 */
} VofaOperation_t;                               /* 操作码使用 ASCII 字符。 */

typedef struct {                                 /* 一条完整的 VOFA+ 调参指令。 */
    uint8_t packet[VOFA_CMD_FRAME_SIZE];         /* 保留参数类型、操作码和四字节浮点值。 */
    volatile uint8_t completion_flag;            /* 中断写完置一，主循环取走后清零。 */
} VofaCommand_t;                                 /* 接收队列中的单个槽位。 */

/* 编码器数据结构*/
typedef struct {
    int32_t v_int;                               /* 原始速度值 */
    int32_t t_int;                               /* 占空比值 */
    volatile int32_t EncoderCount;               /* 编码器累计脉冲计数 */
    float pos;                                   /* 换算后的位置，单位 rad */
    float vel;                                   /* 换算后的速度，单位 rad/s */
    float V;                                     /* 线速度 cm/s */
    float X;                                     /* 累计位移 cm */
} Encoder_t;

/* PID 控制器参数和运行状态 */
typedef struct {
    uint8_t mode;                                /* PID 模式：位置式或增量式 */
    fp32 Kp;                                     /* 比例系数 */
    fp32 Ki;                                     /* 积分系数 */
    fp32 Kd;                                     /* 微分系数 */
    fp32 max_out;                                /* PID 总输出限幅 */
    fp32 max_iout;                               /* 积分项输出限幅 */
    fp32 set;                                    /* 目标值 */
    fp32 fdb;                                    /* 反馈值 */
    fp32 out;                                    /* PID 总输出 */
    fp32 Pout;                                   /* 比例项输出 */
    fp32 Iout;                                   /* 积分项输出 */
    fp32 Dout;                                   /* 微分项输出 */
    fp32 Dbuf[3];                                /* 微分缓存：当前值、上一次、上上次 */
    fp32 error[3];                               /* 误差缓存：当前误差、上一次、上上次 */
} Pid_t;

/* 电机使能状态 */
typedef enum {
    Enable = 1,                                  /* 模块或电机使能 */
    Disable = 0,                                 /* 模块或电机失能 */
} Motor_State;

/* 电机结构 */
typedef struct {
	Motor_State state;                           /*电机状态，即pid模式*/
	  int ERF;                                   /*编码器读取频率*/
	  int EL;                                     /*编玛器线数*/
	  float TR;                                  /*轮胎半径*/	  
	  fp32 ExpectOutput;
	  int Output;
} BrushMotor_t;

/* 电机组结构 */
typedef struct {
    Pid_t* PidSelfTurn;                          /* 灰度巡线转向环 PID */
    Pid_t* PidYaw;                               /* IMU 航向保持 PID */
    BrushMotor_t* MotorLeft;
    BrushMotor_t* MotorRight;
    Encoder_t* EncoderLeft;
    Encoder_t* EncoderRight;
    Pid_t* Left;
    Pid_t* Right;
} Motors_t;

/* 系统采样时间状态 */
typedef struct {
    volatile float last_time;                    /* 上一次采样时间，单位 ms */
    volatile float current_time;                 /* 当前采样时间，单位 ms */
    volatile float period;                       /* 采样周期，单位 ms */
    volatile uint16_t period_int;                /* 取整后的采样周期，单位 ms */
} systime;

/* 串口环形队列，UART3 接收和 UART2 发送各自使用独立的单写单读实例。 */
typedef struct {
    uint8_t buffer[RING_BUF_SIZE];               /* 队列数据缓存区 */
    volatile uint16_t head;                      /* 出队读取下标 */
    volatile uint16_t tail;                      /* 入队写入下标 */
} RingQueue_t;

/* 串口数据帧解析状态 */
typedef enum {
    PARSE_HEAD1,                                 /* 等待帧头字节 1 */
    PARSE_HEAD2,                                 /* 等待帧头字节 2 */
    PARSE_LEN,                                   /* 等待有效数据长度 */
    PARSE_DATA,                                  /* 接收有效数据字节 */
    PARSE_CHECK,                                 /* 等待校验和 */
    PARSE_TAIL1,                                 /* 等待帧尾字节 1 */
    PARSE_TAIL2                                  /* 等待帧尾字节 2 */
} ParseState_t;

/* 串口数据帧解析上下文 */
typedef struct {
    ParseState_t state;                          /* 当前解析状态 */
    uint8_t data_len;                            /* 期望接收的有效数据长度 */
    uint8_t data_buf[MAX_DATA_LEN];              /* 有效数据缓存区 */
    uint8_t data_cnt;                            /* 已接收的有效数据字节数 */
    uint8_t check_sum;                           /* 累加校验和 */
} FrameParse_t;

typedef struct {                                 /* 保存一份已通过校验的 UART3 数据帧。 */
    uint32_t number;                             /* 从上电开始累计的有效接收帧号。 */
    uint32_t ms;                                 /* 主循环解析出完整帧时的车端毫秒数。 */
    uint16_t size;                               /* 含帧头、长度、校验和帧尾的总字节数。 */
    uint8_t bytes[MAX_DATA_LEN + 6U];            /* 数据区另加六个协议字节，可容纳最大帧。 */
} UartSnapshot;                                  /* 只在主循环中访问，中断仍然只负责入队。 */

/* 三轴向量，用于陀螺仪、加速度计和姿态算法输入 */
typedef struct {
    float x;                                     /* X 轴数值 */
    float y;                                     /* Y 轴数值 */
    float z;                                     /* Z 轴数值 */
} Axis3f;

/* ICM42688 传感器数据和状态 */
typedef struct {
    int16_t RawAccel[3];                         /* 三轴加速度计原始 ADC 数据 */
    int16_t RawGyro[3];                          /* 三轴陀螺仪原始 ADC 数据 */
    int16_t RawTemp;                             /* 温度原始 ADC 数据 */
    float Accel[3];                              /* 加速度，单位 m/s^2 */
    float Gyro[3];                               /* 角速度，单位 rad/s */
    float GyroOffset[3];                         /* 陀螺仪零偏，单位 rad/s */
    float Temperature;                           /* 芯片温度，单位 摄氏度 */
    uint8_t ChipID;                              /* WHO_AM_I 芯片 ID */
    uint8_t InitError;                           /* 初始化错误码 */
    uint8_t LastGyroSaturated;                   /* 上一次陀螺仪读数是否接近量程上限 */
    uint8_t LastAccelSaturated;                  /* 上一次加速度计读数是否接近量程上限 */
} ICM42688_t;

/* ICM42688 初始化错误标志 */
typedef enum {
    ICM42688_NO_ERROR = 0x00,                    /* 无错误 */
    ICM42688_NO_SENSOR = 0x01,                   /* 未找到芯片或 WHO_AM_I 不匹配 */
    ICM42688_CONFIG_ERROR = 0x02,                /* 寄存器配置失败 */
} ICM42688_Error_t;

/* 姿态解算输出状态 */
typedef struct {
    float q[4];                                  /* 四元数 q0/q1/q2/q3 */
    float Roll;                                  /* 横滚角，单位 rad */
    float Pitch;                                 /* 俯仰角，单位 rad */
    float Yaw;                                   /* 偏航角，单位 rad，范围约为 -pi 到 pi */
    float YawTotalAngle;                         /* 带圈数累计的连续偏航角 */
    int32_t YawRoundCount;                       /* 偏航角跨越正负 pi 的圈数计数 */
} IMU_Attitude_t;


// 灰度传感器数据结构
typedef struct
{
    // 传感器位状态
    uint8_t bit0 : 1;
    uint8_t bit1 : 1;
    uint8_t bit2 : 1;
    uint8_t bit3 : 1;
    uint8_t bit4 : 1;
    uint8_t bit5 : 1;
    uint8_t bit6 : 1;
    uint8_t bit7 : 1;
    uint8_t BinaryData;        // 二进制数据
    uint8_t GraySensorNoData;  // 传感器无数据标志
    
    // ADC原始值存储
    uint16_t adc0_raw;  // bit0对应的ADC原始值
    uint16_t adc1_raw;  // bit1对应的ADC原始值
    uint16_t adc2_raw;  // bit2对应的ADC原始值
    uint16_t adc3_raw;  // bit3对应的ADC原始值
    uint16_t adc4_raw;  // bit4对应的ADC原始值
    uint16_t adc5_raw;  // bit5对应的ADC原始值
    uint16_t adc6_raw;  // bit6对应的ADC原始值
    uint16_t adc7_raw;  // bit7对应的ADC原始值
    
    // 校准数据
    uint16_t calibrated_white[8];  // 白色校准值数组
    uint16_t calibrated_black[8];  // 黑色校准值数组
    
    // 归一化系数
    float normal_factor[8];        // 每个传感器的归一化系数
    uint16_t adc_bits;             // ADC位数对应的满量程值(如12位=4096)
    float last_turn_angle;         // 上一次有效巡线转向偏差（短暂丢线保持）
} GraySensor_t;
	
//蜂鸣器
typedef struct
{
	int8_t 	BuzzerFlag;
	int16_t BuzzerCount;
}Buzzer_t;



//任务状态
typedef struct {
	int8 Carstartflag;//启动标志位
	int8 StTrPreFlag;//声光倒计时
	int16 TaskFlag;//第几问
	int16 TaskState;//阶段标志位
  int16 LastTaskStat;//路径计时
	int16 LapCount;//圈数
	int16 StartDelayTicks;//发车倒计时 tick (50Hz)
	
	float  AverageSpeed;///平均速度
	float  Deltayaw;//航向偏差
	float  Datumyaw;//基准航向角
	float  StartYaw;//发车初始航向角（固定基准，避免弧线出口误差累积）
  	
}Task_t;
	
	


/*整车的数据结构*/
typedef struct{
	 Motors_t*  Motors;
	 IMU_Attitude_t *IMU;
	 GraySensor_t *GraySensor_t;
	 Buzzer_t *buzzer;
	 Task_t *task;
	 
}Car_t;

#endif
