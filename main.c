#include "AllHeader.h"


int main(void)
{
	// 系统配置初始化  System configuration initialization
	SYSCFG_DL_init();       
	 // OLED显示屏初始化  OLED display initialization
	OLED_Init();            
	OLED_ShowString(0, 0, "BOOT", 8, 1);
	OLED_Refresh();
	 // 串口通信初始化  USART communication initialization
	USART_Init();           
	 
	Init_Motor_PWM();
   //初始化电机编码器
  encoder_init(); 
//  电机控速pid初始化
  PID_Param_Init();

	uart0_send_string("$0,0,1#");
	// 上电先给出直行目标；之后固定每20ms使用最新红外数据更新巡线。
	LineWalking();
	u8 oled_update_divider = 0;
	
	while (1)                
	{
		bool oled_update_due = false;

		bool line_control_due = false;

		__disable_irq();
		if (line_control_20ms_flag != 0)
		{
			line_control_20ms_flag = 0;
			line_control_due = true;
		}
		__enable_irq();

		if (line_control_due)
		{
			LineWalking();
			oled_update_divider++;
			if (oled_update_divider >= 5)
			{
				oled_update_divider = 0;
				oled_update_due = true;
			}
		}

		if (oled_update_due)
		{
			u8 error_value = (IR_tracking_error < 0) ?
				(u8)(-IR_tracking_error) : (u8)IR_tracking_error;

			OLED_ShowString(0, 0, "E:", 8, 1);
			if (IR_tracking_error < 0)
				OLED_ShowString(12, 0, "L", 8, 1);
			else if (IR_tracking_error > 0)
				OLED_ShowString(12, 0, "R", 8, 1);
			else
				OLED_ShowString(12, 0, "C", 8, 1);
			OLED_ShowNum(20, 0, error_value, 1, 8, 1);

			OLED_ShowString(36, 0, "RX:", 8, 1);
			OLED_ShowNum(54, 0, IR_valid_frame_count % 1000, 3, 8, 1);
			OLED_ShowString(76, 0, "N:", 8, 1);
			OLED_ShowNum(88, 0, IR_last_field_count, 1, 8, 1);

			OLED_ShowString(0, 9, "RAW:", 8, 1);
			OLED_ShowNum(24, 9, IR_raw_frame_count % 1000, 3, 8, 1);

			OLED_ShowString(0, 25, "IR:", 8, 1);
			for (int i = 0; i < IR_Num; i++)
			{
				OLED_ShowNum(20 + i * 10, 25, IR_Data_number[i], 1, 8, 1);
			}
			OLED_Refresh();
		}
	}	

}













