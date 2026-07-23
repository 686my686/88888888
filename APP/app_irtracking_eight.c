#include "app_irtracking_eight.h"

#define IRTrack_Trun_KP (400)
#define IRTrack_Trun_KI (0)
#define IRTrack_Trun_KD (120)

int pid_output_IRR = 0;
volatile int8_t IR_tracking_error = 0;


#define IRR_SPEED 			  350  //巡线前进速度	Line patrol speed
#define IR_TURN_FILTER	  (0.30f) //小偏差低通滤波系数
#define IR_TURN_MAX_OUTPUT (1000.0f) //巡线最大转向量，与电机速度/PWM上限解耦
#define IR_TURN_DIAGNOSTIC_MODE   (0)     //1: 非零误差直接使用极限转向，0: 使用PID
#define IR_TURN_DIAGNOSTIC_OUTPUT (2200)  //外轮高速、内轮接近停止

float APP_IR_PID_Calc(int8_t actual_value)
{

	float raw_turn = 0;
	int8_t error;
	static int8_t error_last=0;
	static float IRTrack_Integral;//积分	integral
	static float filtered_turn=0;
	
	error=actual_value;
	
	IRTrack_Integral +=error;
	
	//位置式pid	Position pid
	raw_turn=error*IRTrack_Trun_KP
							+IRTrack_Trun_KI*IRTrack_Integral
							+(error - error_last)*IRTrack_Trun_KD;
	


	if (raw_turn > IR_TURN_MAX_OUTPUT)
			raw_turn = IR_TURN_MAX_OUTPUT;
	if (raw_turn < -IR_TURN_MAX_OUTPUT)
			raw_turn = -IR_TURN_MAX_OUTPUT;

	//小偏差逐步改变转向量，严重偏离时立即使用完整转向量救车。
	if ((error >= 3) || (error <= -3))
			filtered_turn = raw_turn;
	else
			filtered_turn += IR_TURN_FILTER * (raw_turn - filtered_turn);

	error_last = error;
	return filtered_turn;
}

 
 

void deal_IRdata(u8 *x1,u8 *x2,u8 *x3,u8 *x4,u8 *x5,u8 *x6,u8 *x7,u8 *x8)
{

	
*x1 = IR_Data_number[0];
*x2 = IR_Data_number[1];
*x3 = IR_Data_number[2];
*x4 = IR_Data_number[3];
*x5 = IR_Data_number[4];
*x6 = IR_Data_number[5];
*x7 = IR_Data_number[6];
*x8 = IR_Data_number[7];
}


void LineWalking(void)
{
	static const int8_t sensor_weight[IR_Num] = {-7, -5, -3, -1, 1, 3, 5, 7};
	static int8_t last_nonzero_error = 0;
	int16_t weighted_sum = 0;
	u8 active_count = 0;
	int8_t err;

	//传感器值0表示检测到黑线，使用八路位置权重计算黑线重心。
	for (u8 i = 0; i < IR_Num; i++)
	{
		if (IR_Data_number[i] == 0)
		{
			weighted_sum += sensor_weight[i];
			active_count++;
		}
	}

	if (active_count > 0)
	{
		err = (int8_t)(weighted_sum / active_count);
		if (err != 0)
			last_nonzero_error = err;
	}
	else
	{
		//完全丢线时沿最后一次偏离方向急转，避免错误地继续直行。
		if (last_nonzero_error < 0)
			err = -7;
		else if (last_nonzero_error > 0)
			err = 7;
		else
			err = 0;
	}

	IR_tracking_error = err;

#if IR_TURN_DIAGNOSTIC_MODE
	if (err > 0)
			pid_output_IRR = IR_TURN_DIAGNOSTIC_OUTPUT;
	else if (err < 0)
			pid_output_IRR = -IR_TURN_DIAGNOSTIC_OUTPUT;
	else
			pid_output_IRR = 0;
#else
	pid_output_IRR = (int)(APP_IR_PID_Calc(err));
#endif

	Motion_Car_Control(IRR_SPEED, 0, pid_output_IRR);

}

//检测现在位于黑线还是在白线上	Detection is now on the black line or on the white line
int LineCheck(void)
{
	int if_have = 0;
    static u8 x1,x2,x3,x4,x5,x6,x7,x8;
	deal_IRdata(&x1,&x2,&x3,&x4,&x5,&x6,&x7,&x8);
	//Traversing the grayscale sensor
	if(!x1)
	{
		if_have = 1;
	}
    if(!x2)
	{
		if_have = 1;
	}
    if(!x3)
	{
		if_have = 1;
	}
	if(!x4)
	{
		if_have = 1;
	}
	if(!x5)
	{
		if_have = 1;
	}
	if(!x6)
	{
		if_have = 1;
	}
    if(!x7)
	{
		if_have = 1;
	}
    if(!x8)
	{
		if_have = 1;
	}
		
	//If a black line is detected
	if(if_have >= 1) 
	{
		  return BLACK;
	}
	else
	{
		  return WHITE;
	}
}




