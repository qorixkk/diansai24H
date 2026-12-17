#include "headfile.h"
#include "lora.h"          /* UART1 透传驱动，负责分批写入串口。 */
#include "lora_status.h"   /* 小车状态采集和组帧接口。 */
#include "BoardComm.h"     /* UART2 向副板上报运动数据的协议接口。 */

Car_t car;
extern volatile uint8 imuflag;
extern volatile uint8 controlflag;

static uint32_t lcd_last_ms;
static uint8_t imu_status = ICM42688_NO_SENSOR;

void duty_imu_50hz(void)
{
    static uint32_t last_tick;
    static uint8_t initialized;
    uint32_t now_tick = micros();
    float dt;

    dt = (float)(now_tick - last_tick) * 0.000001f;
    last_tick = now_tick;
    IMU_Attitude_SetStaticBiasEnable((car.task == NULL) || (car.task->Carstartflag == 0));
    IMU_Attitude_Update(dt);
}

void duty_50hz(void)
{
    BuzzerDataUpdate(car.buzzer);
    EncoderDataUpdate(car.Motors);

    if ((car.task != NULL) && (car.task->Carstartflag != 0) && (car.task->StartDelayTicks > 0)) {
        MotorStop(car.Motors);
        car.task->StartDelayTicks--;
        if ((car.task->StartDelayTicks == (TASK_START_DELAY_TICKS / 2)) ||
            (car.task->StartDelayTicks == 0)) {
            BuzzerBee(car.buzzer);
        }
        return;
    }

    if (car.task->TaskFlag == 1) {
        Task1(car);
    } else if (car.task->TaskFlag == 2) {
        Task2(car);
    } else if (car.task->TaskFlag == 3) {
        Task3(car);
    } else if (car.task->TaskFlag == 4) {
        Task4(car);
    }
}

int main(void)
{
    SYSCFG_DL_init();
    DL_GPIO_setPins(CS_PORT, CS_PIN_6_PIN);
    uart0_init();
    UART2_TxInit();             /* 硬件 UART2 使用 PA21 发送，独立于 UART3 的接收队列。 */
    LoRa_Init(LORA_PORT_DATA);  /* MD0 接地时使用透传，串口配置已由 SysConfig 完成。 */
    MotorInit(&car.Motors);
    Vofa_Init(car.Motors);      /* 启用 UART0 接收滑钮调参指令。 */
    GraySensorInit(&car.GraySensor_t);
    EncodersInit(car.Motors);
    BeepInit(&car.buzzer);
    imu_status = ICM42688_Init();
    Task_Init(&car.task);
    
    IMU_Attitude_Init();
    
    car.IMU = &IMU_Attitude;

    LCD_Init();
    LCD_Clear(LCD_BLACK);
    LCD_DebugInit();
    LCD_ShowBootStatus(imu_status);
   

    lcd_last_ms = millis();
    Time_Init();

    while (1) {
        if (imuflag) {
            imuflag = 0;
            duty_imu_50hz();
        }

        if (controlflag) {
            controlflag = 0;
            duty_50hz();
            BoardComm_Task(&car);          /* 读取本周期的速度和位移，整帧入队后交给发送中断。 */
        }

        Key_Task_Handle();
        Vofa_Task();                         /* 处理滑钮指令，更新速度环 PID。 */
        LoRaStatus_Task(&car, imu_status);  /* 按上报周期采样并提交一帧小车状态。 */
        LoRa_Process();                     /* 每一轮都发送待发字节，不能只在采样时调用。 */

        if ((car.task->Carstartflag == 0) && ((millis() - lcd_last_ms) >= 50U)) {
            lcd_last_ms = millis();
            GraySensorDataUpdate(car.GraySensor_t);
            LCD_DebugUpdate(car);
        }
    }
}
