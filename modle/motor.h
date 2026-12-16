#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>
#include <ti/devices/msp/peripherals/hw_gptimer.h>

void PWMStart(GPTIMER_Regs *gptimer);
void PWMStop(GPTIMER_Regs *gptimer);
void PWM_OUTput(uint16_t witdh1,uint16_t witdh2);
void PWM_GetDutyPermille(uint16_t *left, uint16_t *right); /* 读取左右轮 PWM 占空比，千分之一对应 0.1%。 */


#endif
