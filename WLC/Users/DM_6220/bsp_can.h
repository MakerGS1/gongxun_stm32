#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "main.h"


extern void BSP_CAN_Init(void);

typedef struct {
		CAN_HandleTypeDef *hcan;
    CAN_TxHeaderTypeDef Header;
    uint8_t	Data[8];
    uint32_t send_mail_box; 
}CAN_TxFrame_TypeDef;

typedef struct {
		CAN_HandleTypeDef *hcan;
    CAN_RxHeaderTypeDef Header;
    uint8_t 			Data[8];
} CAN_RxFrame_TypeDef;

extern  CAN_TxFrame_TypeDef   CAN1TxFrame;
	   
#endif
