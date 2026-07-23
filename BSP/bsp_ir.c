#include "bsp_ir.h"
#include "stdio.h"
#include "string.h"

u8 IR_Data_number[IR_Num];// 存储解析出的数字值 (Store parsed numeric values)
char IR_recv_buff[USART_RECEIVE_LENGTH];    // 串口接收缓冲区 (USART receive buffer)
volatile int IR_recv_length = 0;            // 接收数据长度 (Length of received data)
volatile u8 IR_recv_complete_flag = 0;    // 接收完成标志位 (Receive completion flag)
volatile u8 IR_last_field_count = 0;
volatile u32 IR_valid_frame_count = 0;

/**
 * @brief 红外接收串口配置函数
 * @brief IR receive USART configuration function
 */
void IR_usart_config(void)
{
    // 清除串口中断标志
    // Clear USART interrupt flag
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    // 使能串口中断
    // Enable USART interrupt
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);

}

/**
 * @brief 红外数据解析函数
 * @brief IR data analysis function
 */
bool IRDataAnalysis(void)
{
    char frame[60];
    char *frame_start;
    char *frame_end;
    char *token;
    u8 parsed_data[IR_Num];
    u8 parsed_count = 0;
    int frame_length;

    if (IR_recv_complete_flag == 0)
    {
        return false;
    }

    // 只在复制共享缓冲区时短暂关中断，字符串解析放在主循环中完成。
    __disable_irq();
    frame_length = IR_recv_length;
    if ((frame_length > 0) && (frame_length < (int)sizeof(frame)))
    {
        memcpy(frame, IR_recv_buff, frame_length);
    }
    IR_recv_complete_flag = 0;
    IR_recv_length = 0;
    IR_recv_buff[0] = '\0';
    __enable_irq();

    if ((frame_length <= 0) || (frame_length >= (int)sizeof(frame)))
    {
        return false;
    }
    frame[frame_length] = '\0';
    memcpy(parsed_data, IR_Data_number, sizeof(parsed_data));

    frame_start = strchr(frame, '$');
    if ((frame_start == NULL) || (frame_start[1] != 'D'))
    {
        IR_last_field_count = 0;
        return false;
    }

    frame_end = strchr(frame_start, '#');
    if (frame_end == NULL)
    {
        IR_last_field_count = 0;
        return false;
    }
    *frame_end = '\0';

    token = strtok(frame_start, ",");
    while ((token != NULL) && (parsed_count < IR_Num))
    {
        char *sensor = strchr(token, 'x');
        if (sensor != NULL)
        {
            char *colon = strchr(sensor, ':');
            if (colon != NULL)
            {
                char *value = colon + 1;
                while ((*value == ' ') || (*value == '\t'))
                {
                    value++;
                }

                if ((*value == '0') || (*value == '1'))
                {
                    parsed_data[parsed_count++] = (u8)(*value - '0');
                }
            }
        }
        token = strtok(NULL, ",");
    }

    // 与原厂程序一致：按字段出现顺序更新；残缺帧保留未收到通道的旧值。
    IR_last_field_count = parsed_count;
    if (parsed_count == 0)
    {
        return false;
    }

    memcpy(IR_Data_number, parsed_data, sizeof(IR_Data_number));
    IR_valid_frame_count++;
    return true;
}

/**
 * @brief UART0中断处理函数
 * @brief UART0 interrupt handler function
 */
void UART_0_INST_IRQHandler(void)
{
    uint8_t RecvDATA = 0;  // 接收的字节数据 (Received byte data)

    // 检查中断来源
    // Check interrupt source
    switch (DL_UART_getPendingInterrupt(UART_0_INST))
    {
        case DL_UART_IIDX_RX: // 接收中断 (Receive interrupt)
            RecvDATA = DL_UART_Main_receiveData(UART_0_INST);  // 读取接收的数据 (Read received data)

            // 主循环尚未取走完整帧时，丢弃后续字节，防止两帧粘连。
            if (IR_recv_complete_flag != 0)
            {
                break;
            }

            // '$' 表示新帧开始，可以丢弃前面的噪声或残帧。
            if (RecvDATA == '$')
            {
                IR_recv_length = 0;
            }

            // 检查缓冲区是否已满
            // Check if buffer is full
            if (IR_recv_length >= USART_RECEIVE_LENGTH - 1)
            {
                // 缓冲区满，重置接收状态（丢弃数据）
                // Buffer is full, reset receive status (discard data)
                IR_recv_complete_flag = 0;
                IR_recv_length = 0;
                IR_recv_buff[0] = '\0';
                break;
            }

            // 存储接收的数据到缓冲区
            // Store received data into buffer
            IR_recv_buff[IR_recv_length++] = RecvDATA;
            IR_recv_buff[IR_recv_length] = '\0';  // 确保字符串终止 (Ensure string termination)

            // 收到 '#' 时标记接收完成
            // Mark reception complete when '#' is received
            if (RecvDATA == '#')
            {
                IR_recv_complete_flag = 1;
            }
            break;

        default: // 其他中断（如发送中断） (Other interrupts, e.g., transmit interrupt)
            break;
    }
}
