#ifndef VOFA_H                              /* 避免调参接口重复声明。 */
#define VOFA_H                              /* 标记头文件已包含。 */

#include "databyte.h"                       /* 使用电机结构和滑钮指令定义。 */

void Vofa_Init(Motors_t *motors);           /* 绑定左右轮速度环，开启 UART0 接收。 */
void Vofa_Task(void);                       /* 主循环每轮处理至多一条滑钮指令。 */

#endif                                      /* 结束调参接口声明。 */
