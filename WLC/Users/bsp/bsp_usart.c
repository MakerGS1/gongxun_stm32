#include "bsp_usart.h"
#include "usart.h"
#include "Emm_V5.h"
#include "tjc_usart_hmi.h"
#include "string.h"
#include "go_m8010_motor.h"
#include "gom_protocol.h"

float pos = 0.0f, Motor_Cur_Pos = 0.0f;
  // 定义实时转速全局变量
float vel = 0.0f, Motor_Vel = 0.0f;

uint8_t usart1_rx_buffer[USART1_RX_BUFFER_LEN];
uint16_t usart1_rx_buffer_count;
uint8_t usart2_rx_buffer[USART2_RX_BUFFER_LEN];
uint16_t usart2_rx_buffer_count;
uint8_t usart3_rx_buffer[USART3_RX_BUFFER_LEN];
uint16_t usart3_rx_buffer_count;
uint32_t usart3_checksum;
uint8_t usart4_rx_buffer[10];
char str[100];

extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;

void buffer_to_sys_params(SysParams_t sysParams);

void bsp_usart_init(void)
{
    //电机接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1_rx_buffer, USART1_RX_BUFFER_LEN);
    //陀螺仪接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, usart2_rx_buffer, USART2_RX_BUFFER_LEN);
    uint8_t temp[5] = {0xFF, 0xAA, 0x76, 0x00, 0x00};
    HAL_UART_Transmit(&huart2, temp, 5, 0xffff);
    //上位机接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, usart3_rx_buffer, USART3_RX_BUFFER_LEN);
    //串口屏
    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, usart4_rx_buffer, 10);
    sprintf(str, "page main\xff\xff\xff");
    tjc_send_string(str);
}

/// @brief 张大头电机串口命令发送转HAL库
/// @param cmd 命令指针
/// @param len 长度
void usart_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
    HAL_UART_Transmit(&huart1, (const uint8_t *)cmd, len, 0xFFFF);
	vTaskDelay(1);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart1)
    {
        //数据长度
        usart1_rx_buffer_count = USART1_RX_BUFFER_LEN - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
		//实时速度处理
        buffer_to_cpos();
        buffer_to_car_status(&chassis);
        //下一次接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1_rx_buffer, USART1_RX_BUFFER_LEN);
    }

    if (huart == &huart2)
    {
        //数据长度
        usart2_rx_buffer_count = USART2_RX_BUFFER_LEN - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
        //缓冲区转换累计角度
        buffer_to_accumulated_angle(&chassis);
        //下一次接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, usart2_rx_buffer, USART2_RX_BUFFER_LEN);
    }

    if (huart == &huart3)
    {
        //数据长度
        usart3_rx_buffer_count = USART3_RX_BUFFER_LEN - __HAL_DMA_GET_COUNTER(&hdma_usart3_rx);
		chassis.timeout_flag = 0;
		chassis.sys_tick_count = 0;
        //上位机数据处理
        usart3();
        //下一次接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, usart3_rx_buffer, USART3_RX_BUFFER_LEN);
    }    

    if (huart == &huart4)
    {
        if (usart4_rx_buffer[0] == 0x55 && usart4_rx_buffer[1] == 0x01)
        {
            chassis.start = 1;
        }
        
        HAL_UARTEx_ReceiveToIdle_DMA(&huart4, usart4_rx_buffer, 10);
    }
    
}

/// @brief 缓冲区转实时位置(电机1)
/// @param  空
void buffer_to_cpos(void)
{
	//实时速度处理
    if(usart1_rx_buffer[0] == 1 && usart1_rx_buffer[1] == 0x36 && usart1_rx_buffer_count == 8)
    {
      // 拼接成uint32_t类型
      pos = (uint32_t)(
                        ((uint32_t)usart1_rx_buffer[3] << 24)    |
                        ((uint32_t)usart1_rx_buffer[4] << 16)    |
                        ((uint32_t)usart1_rx_buffer[5] << 8)     |
                        ((uint32_t)usart1_rx_buffer[6] << 0)
                      );
      // 转换成角度
      Motor_Cur_Pos = (float)pos * 360.0f / 65536.0f;
      // 符号
      if(usart1_rx_buffer[2]) { Motor_Cur_Pos = -Motor_Cur_Pos; }
    }
}

/// @brief 缓冲区转实时转速(电机1)
/// @param  空
void buffer_to_vel(void)
{
    if(usart1_rx_buffer[0] == 1 && usart1_rx_buffer[1] == 0x35 && usart1_rx_buffer_count == 6)
    {
      // 拼接成uint16_t类型数据
      vel = (uint16_t)(
                        ((uint16_t)usart1_rx_buffer[3] << 8)   |
                        ((uint16_t)usart1_rx_buffer[4] << 0)
                      );
    
      // 实时转速
      Motor_Vel = vel;
    
      // 符号
      if(usart1_rx_buffer[2]) { Motor_Vel = -Motor_Vel; }
    }
}   

/// @brief 缓冲区转系统参数
/// @param sysParams 
void buffer_to_sys_params(SysParams_t sysParams)
{
    switch (sysParams)
    {
        //实时位置(角度)
        case S_CPOS:
            if(usart1_rx_buffer[0] == 1 && usart1_rx_buffer[1] == 0x36 && usart1_rx_buffer_count == 8)
            {
              // 拼接成uint32_t类型
              pos = (uint32_t)(
                                ((uint32_t)usart1_rx_buffer[3] << 24)    |
                                ((uint32_t)usart1_rx_buffer[4] << 16)    |
                                ((uint32_t)usart1_rx_buffer[5] << 8)     |
                                ((uint32_t)usart1_rx_buffer[6] << 0)
                              );
              // 转换成角度
              Motor_Cur_Pos = (float)pos * 360.0f / 65536.0f;
              // 符号
              if(usart1_rx_buffer[2]) { Motor_Cur_Pos = -Motor_Cur_Pos; }
            }
            break;

        //实时转速（PRM）
        case S_VEL:
            if(usart1_rx_buffer[0] == 1 && usart1_rx_buffer[1] == 0x35 && usart1_rx_buffer_count == 6)
            {
              // 拼接成uint16_t类型数据
              vel = (uint16_t)(
                                ((uint16_t)usart1_rx_buffer[3] << 8)   |
                                ((uint16_t)usart1_rx_buffer[4] << 0)
                              );

              // 实时转速
              Motor_Vel = vel;

              // 符号
              if(usart1_rx_buffer[2]) { Motor_Vel = -Motor_Vel; }
            }
            break;

        default:
            break;
    }
}

/// @brief 缓冲区转累计角度
/// @param chassis 
void buffer_to_accumulated_angle(chassis_TypeDef *chassis)
{
    chassis->yaw = (short)((short)usart2_rx_buffer[18] << 8 | usart2_rx_buffer[17]) / 32768.0f * 180.0f;
    //与上一次角度差值
    float delta_angle = chassis->yaw - chassis->previous_angle; 
    // 如果顺时针旋转发生跳变（从180到-180）
    if (delta_angle < -180) {
          chassis->accumulated_angle += (360 + delta_angle);
    }
    // 如果逆时针旋转发生跳变（从-180到180）
    else if (delta_angle > 180) {
          chassis->accumulated_angle -= (360 - delta_angle);
    }
    else {
          // 正常的角度变化
          chassis->accumulated_angle += delta_angle;
    }
    // 更新上一次的角度
    chassis->previous_angle = chassis->yaw;
}


void buffer_to_car_status(chassis_TypeDef *chassis)
{
	if (usart1_rx_buffer[0] == 0x01 && usart1_rx_buffer[1] == 0xFD && usart1_rx_buffer[2] == 0x9F)
	{   
        chassis->car_status = STOP;
	}
	// else if(usart1_rx_buffer[0] == 0x01 && usart1_rx_buffer[1] == 0xFF && usart1_rx_buffer[2] == 0x02)
	// {
    //     chassis->car_status = RUN;
	// }

    //清除
//	for (uint8_t i = 0; i < usart1_rx_buffer_count ; i++)
//	{
//		usart1_rx_buffer[i] = 0x00;
//	}
}

/// @brief 上位机消息处理
/// @param  空
void usart3(void)
{
    usart3_checksum = 0;//校验和清零
    //计算校验和
    //公式数据之和的低八位
	for (uint8_t i = 1; i < usart3_rx_buffer_count - 2; i++)
	{
		usart3_checksum += usart3_rx_buffer[i];
	}
	usart3_checksum = usart3_checksum & 0xFF;

	/*判断帧头、帧尾、校验和*/
	if(usart3_rx_buffer[0] == 0xA5 && usart3_rx_buffer[usart3_rx_buffer_count - 1] == 0x5A && usart3_rx_buffer[usart3_rx_buffer_count - 2] == usart3_checksum)
	{
        //扫码任务
        if (chassis.car_task == scan_the_QR_code)
        {
            if (usart3_rx_buffer[1] != 0 && usart3_rx_buffer[2] != 0 &&
                usart3_rx_buffer[3] != 0 && usart3_rx_buffer[5] != 0 && 
                usart3_rx_buffer[6] != 0 && usart3_rx_buffer[7] != 0 ) {
                
                //搬运码获取
				chassis.RGB[0] = usart3_rx_buffer[1]-48;
				chassis.RGB[1] = usart3_rx_buffer[2]-48;
				chassis.RGB[2] = usart3_rx_buffer[3]-48;
				chassis.RGB[3] = usart3_rx_buffer[5]-48;
				chassis.RGB[4] = usart3_rx_buffer[6]-48;
				chassis.RGB[5] = usart3_rx_buffer[7]-48;
                //发送数据给串口屏
				tjc_usart_transmit();
					
               chassis.car_task = grab_yuanliaoqu;
            }
        }
        else
        {
		    chassis.Material_Color = (Material_ColorTypeDef)usart3_rx_buffer[1];//颜色赋值
		    chassis.data[Red].data_x = (usart3_rx_buffer[2] << 8)  | usart3_rx_buffer[3];//x坐标值
		    chassis.data[Red].data_y = (usart3_rx_buffer[4] << 8)  | usart3_rx_buffer[5];//y坐标值

		    chassis.data[Green].data_x = (usart3_rx_buffer[6] << 8)  | usart3_rx_buffer[7];//x坐标值
		    chassis.data[Green].data_y = (usart3_rx_buffer[8] << 8)  | usart3_rx_buffer[9];//y坐标值

		    chassis.data[Blue].data_x = (usart3_rx_buffer[10] << 8)  | usart3_rx_buffer[11];//x坐标值
		    chassis.data[Blue].data_y = (usart3_rx_buffer[12] << 8)  | usart3_rx_buffer[13];//y坐标值
            
            //移动判断
		    chassis.data[Red].dx = chassis.data[Red].data_x - chassis.data[Red].prev_x;
		    chassis.data[Red].dy = chassis.data[Red].data_y - chassis.data[Red].prev_y;

            chassis.data[Green].dx = chassis.data[Green].data_x - chassis.data[Green].prev_x;
		    chassis.data[Green].dy = chassis.data[Green].data_y - chassis.data[Green].prev_y;

            chassis.data[Blue].dx = chassis.data[Blue].data_x - chassis.data[Blue].prev_x;
		    chassis.data[Blue].dy = chassis.data[Blue].data_y - chassis.data[Blue].prev_y;

		    // chassis.dy = chassis.data_y - chassis.prev_y;
		    if (ABS(chassis.data[Red].dx) < MOVEMENT_THRESHOLD || ABS(chassis.data[Red].dy) < MOVEMENT_THRESHOLD ||
                ABS(chassis.data[Green].dx) < MOVEMENT_THRESHOLD || ABS(chassis.data[Green].dy) < MOVEMENT_THRESHOLD ||
                ABS(chassis.data[Blue].dx) < MOVEMENT_THRESHOLD || ABS(chassis.data[Blue].dy) < MOVEMENT_THRESHOLD)
		    {
		    	chassis.Material_movement = DISABLE;
		    }
		    else
		    {
		    	chassis.Material_movement = ENABLE;
		    }

            chassis.data[Red].prev_x = chassis.data[Red].data_x;
            chassis.data[Red].prev_y = chassis.data[Red].data_y;

            chassis.data[Green].prev_x = chassis.data[Green].data_x;
            chassis.data[Green].prev_y = chassis.data[Green].data_y;

            chassis.data[Blue].prev_x = chassis.data[Blue].data_x;
            chassis.data[Blue].prev_y = chassis.data[Blue].data_y;


            // chassis.prev_x = chassis.data_x;
		    // chassis.prev_y = chassis.data_y;
        }
	}
}

void tjc_usart_transmit(void)
{

    uint8_t txt[19];

    txt[0] = 0x74;
    txt[1] = 0x30;
    txt[2] = 0x2E;
    txt[3] = 0x74;
    txt[4] = 0x78;
    txt[5] = 0x74;
    txt[6] = 0x3D;
    txt[7] = 0x22;
	
	txt[8] = 	chassis.RGB[0] + 48;
	txt[9] = 	chassis.RGB[1] + 48;
	txt[10] = 	chassis.RGB[2] + 48;
	                                     
    txt[11] = 0x2B;                     
	                                     
	txt[12] = chassis.RGB[3]+ 48;
	txt[13] = chassis.RGB[4] + 48;
	txt[14] = chassis.RGB[5] + 48;

	txt[15] = 0x22;
    txt[16] = 0xFF;
    txt[17] = 0xFF;
    txt[18] = 0xFF;

    HAL_UART_Transmit(&huart4, txt, 19,50);
}
