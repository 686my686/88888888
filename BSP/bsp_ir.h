#ifndef _BSP_IR_H_
#define _BSP_IR_H_

#include "AllHeader.h"

/* 串口缓冲区的数据长度 */
#define USART_RECEIVE_LENGTH  200
#define IR_Num 8 //探头数量
#define IR_DATA_TIMEOUT_TICKS 10 // 10 * 20 ms = 200 ms

extern volatile u8 IR_recv_complete_flag;
extern u8 IR_Data_number[];
void IR_usart_config(void);
bool IRDataAnalysis(void);
void IRDataTimeoutTick(void);
bool IRDataIsValid(void);
#endif
