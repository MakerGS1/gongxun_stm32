#ifndef BSP_USART_H
#define BSP_USART_H

#include "main.h"
#include "usart.h"
#include "cmsis_os.h"
#include "Emm_V5.h"
#include "chassis_task.h"

#define USART1_RX_BUFFER_LEN    20
#define USART2_RX_BUFFER_LEN    22
#define USART3_RX_BUFFER_LEN    20

#define		ABS(x)		((x) > 0 ? (x) : -(x)) 

extern float Motor_Cur_Pos;

void usart_SendCmd(__IO uint8_t *cmd, uint8_t len);
void bsp_usart_init(void);
void buffer_to_cpos(void);
void buffer_to_vel(void);
void buffer_to_accumulated_angle(chassis_TypeDef *chassis);
void buffer_to_car_status(chassis_TypeDef *chassis);
void usart3(void);
void tjc_usart_transmit(void);
#endif
