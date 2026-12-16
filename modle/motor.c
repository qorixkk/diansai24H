#include "headfile.h"

void PWMStart(GPTIMER_Regs *gptimer)
{
	DL_TimerA_startCounter(gptimer);
}      

void PWMStop(GPTIMER_Regs *gptimer)
{
	DL_TimerA_stopCounter(gptimer);
}  


void PWM_OUTput(uint16_t witdh1,uint16_t witdh2)
{
	uint16_t pwm[4]={0};
	
	pwm[0]=witdh1;
	pwm[1]=witdh2;
	
	
	DL_TimerG_setCaptureCompareValue(PWM_0_INST,pwm[0],GPIO_PWM_0_C0_IDX);
	DL_TimerG_setCaptureCompareValue(PWM_0_INST,pwm[1],GPIO_PWM_0_C1_IDX);
	
}

static uint16_t duty_permille(uint32_t compare, uint32_t period) /* 边沿对齐向上计数，比较值为高电平计数。 */
{                                                               /* TIMG7 是 16 位定时器，计算使用 32 位整数。 */
    if (compare >= period) {                                    /* 满量程时将显示值限制在 100%。 */
        return 1000U;                                           /* 1000 个千分点等于整个周期。 */
    }                                                           /* 其余情况按实际周期换算。 */
    return (uint16_t)((compare * 1000U + period / 2U) / period); /* 四舍五入到 0.1%。 */
}                                                               /* 此处只计算占空比，方向由电机引脚控制。 */

void PWM_GetDutyPermille(uint16_t *left, uint16_t *right)      /* 按左右轮顺序读取已写入的比较值。 */
{                                                               /* 仅读取定时器，不改变电机控制。 */
    uint32_t period = DL_TimerG_getLoadValue(PWM_0_INST) + 1U;   /* 计数从零到 LOAD，含两个端点。 */
    uint32_t c0 = DL_TimerG_getCaptureCompareValue(PWM_0_INST, GPIO_PWM_0_C0_IDX); /* 左轮 C0。 */
    uint32_t c1 = DL_TimerG_getCaptureCompareValue(PWM_0_INST, GPIO_PWM_0_C1_IDX); /* 右轮 C1。 */
    *left = duty_permille(c0, period);                          /* 返回左轮占空比。 */
    *right = duty_permille(c1, period);                         /* 返回右轮占空比。 */
}                                                               /* 两路读数使用同一个周期。 */
