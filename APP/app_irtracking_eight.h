#ifndef _APP_IRTRACKING_H_
#define _APP_IRTRACKING_H_


#include "AllHeader.h"

#define BLACK       1        //黑线black
#define WHITE       0        //白线white


#define u8 uint8_t
#define u16 uint16_t

extern volatile int8_t IR_tracking_error;

void LineWalking(void);
int LineCheck(void);

#endif

