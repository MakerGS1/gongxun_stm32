#include "can.h"
#include "bsp_can.h"
#include "dm6220_motor.h"

CAN_RxFrame_TypeDef CAN1_RxFrame;

CAN_TxFrame_TypeDef CAN1TxFrame = {
    .hcan = &hcan1,
    .Header.IDE = CAN_ID_STD,
    .Header.RTR = CAN_RTR_DATA,
    .Header.DLC = 0x08,
}
;

void BSP_CAN_Init(void){

 HAL_CAN_Start(&hcan1);//Ê¹ÄÜCAN1
 
}


static void CAN1_RxFifo0RxHandler(uint32_t *Master_ID,uint8_t Data[8])
{
  DM_Motor_Info_Update(Data,&DM_6220_Motor);
}


void HAL_CAN_RxFifo0Callback(CAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{ 
  
	HAL_CAN_GetRxMessage(hfdcan, CAN_RX_FIFO0, &CAN1_RxFrame.Header, CAN1_RxFrame.Data);
	
  CAN1_RxFifo0RxHandler(&CAN1_RxFrame.Header.StdId,CAN1_RxFrame.Data);
	 
}
	

	
	
	
