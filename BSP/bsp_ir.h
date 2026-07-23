#ifndef _BSP_IR_H_
#define _BSP_IR_H_

#include "AllHeader.h"

/* 串口缓冲区的数据长度 */
#define USART_RECEIVE_LENGTH  200
#define IR_Num 8 //探头数量

extern volatile u8 IR_recv_complete_flag;
extern u8 IR_Data_number[];
extern volatile u8 IR_last_field_count;
extern volatile u32 IR_valid_frame_count;
extern volatile u32 IR_raw_frame_count;
void IR_usart_config(void);
bool IRDataAnalysis(void);
#endif
