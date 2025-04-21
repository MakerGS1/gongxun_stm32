#include "system.h"
#include "cmsis_os.h"
#include "Emm_V5.h"
#include "usart.h"
#include "chassis_task.h"
#include "bsp_usart.h"
#include "dm6220_motor.h"
#include "gom_protocol.h"

extern uint8_t usart3_rx_buffer[USART3_RX_BUFFER_LEN];

/// @brief 系统运行任务，前进、停止。
/// @param argument 
void System_Task(void *argument)
{
    // const TickType_t xFrequency = pdMS_TO_TICKS(1); 
	// TickType_t xLastWakeTime = xTaskGetTickCount();
	
	DM_Motor_Command(&CAN1TxFrame, 0x01, Motor_Enable);
	vTaskDelay(10);
//	DM_Motor_Command(&CAN1TxFrame, 0x01, Motor_Save_Zero_Position);
	// vTaskDelay(5000);
	DM_Motor_CAN_TxMessage(&CAN1TxFrame, &DM_6220_Motor, Position_Velocity_Mode, 3.141593f, 5.f,0,0,0);
    vTaskDelay(1000);
//	usart3_rx_buffer[6] = 1  ;
//	usart3_rx_buffer[7] = 3  ;
//	usart3_rx_buffer[8] = 2  ;
//	usart3_rx_buffer[9] = 2  ;
//	usart3_rx_buffer[10] = 3 ;
//	usart3_rx_buffer[11] = 1 ;

    while (1)
    {
        if (chassis.car_task == scan_the_QR_code)
            HAL_UART_Transmit_DMA(&huart3, (const uint8_t *)"aaa", 3);
        else if (chassis.car_task == grab_yuanliaoqu)
            HAL_UART_Transmit_DMA(&huart3, (const uint8_t *)"bbb", 3);
        else if (chassis.car_task == put_processing || chassis.car_task == put_staging)
            HAL_UART_Transmit_DMA(&huart3, (const uint8_t *)"ccc", 3);
        else if (chassis.car_task == maduo)
            HAL_UART_Transmit_DMA(&huart3, (const uint8_t *)"ddd", 3);
       
		
//		 HAL_UARTEx_ReceiveToIdle_DMA(&huart3, usart3_rx_buffer, USART3_RX_BUFFER_LEN);

        chassis.sys_tick_count ++;
        if (chassis.sys_tick_count >= 40)
        {
            chassis.timeout_flag = 1;
        }
        vTaskDelay(20);
    }
	
}
