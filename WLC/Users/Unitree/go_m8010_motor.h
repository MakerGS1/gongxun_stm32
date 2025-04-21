#ifndef __GO_M8010_MOTOR_H
#define __GO_M8010_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gom_protocol.h"
#include "usart.h"
#include "pid.h"

#define RS485_RxMode()    (HAL_GPIO_WritePin(RS485_REDE_GPIO_Port, RS485_REDE_Pin, GPIO_PIN_RESET))
#define RS485_TxMode()    (HAL_GPIO_WritePin(RS485_REDE_GPIO_Port, RS485_REDE_Pin, GPIO_PIN_SET))

#define GO_M8010_MOTOR_UART     &huart6

#define MOTOR_PID_KP         1.20f    
#define MOTOR_PID_KI         0.1f
#define MOTOR_PID_KD         0.0f 
#define MOTOR_PID_MAX_OUT    40.0f 
#define MOTOR_PID_MAX_IOUT   3.0f 

extern float go_m8010_motor_target_pos;   


typedef struct 
{
    pid_type_def go_m8010_motor_pid;

}go_m8010_motor_t;


void go_m8010_motor_init(void);
void go_m8010_motor_control(MotorCmd_t *cmd);
void go_m8010_motor_data_receive(MotorData_t *data);
void go_m8010_motor_set(fp32 pos);
void RS485_Task_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
