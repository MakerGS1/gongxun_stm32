#include "dm6220_motor.h"

DM_Motor_Info_Typedef DM_6220_Motor = { //6220电机结构体
 
	.CANFrameInfo = {
	.CAN_ID = 0x01, 
	.Master_ID = 0x00, 
	},
 
};

#define P_MAX 12.5f
#define V_MAX 45.f
#define T_MAX 10.f


DM_Motor_Control_Typedef DM_Motor_Control;

static float uint_to_float(int X_int, float X_min, float X_max, int Bits){
    float span = X_max - X_min;
    float offset = X_min;
    return ((float)X_int)*span/((float)((1<<Bits)-1)) + offset;
}

static int float_to_uint(float X_float, float X_min, float X_max, int bits){
    float span = X_max - X_min;
    float offset = X_min;
    return (int) ((X_float-offset)*((float)((1<<bits)-1))/span);
}

void DM_Motor_Command(CAN_TxFrame_TypeDef *TxFrame,uint16_t CAN_ID,uint8_t CMD){

	TxFrame->Header.StdId = CAN_ID;

	TxFrame->Data[0] = 0xFF;
	TxFrame->Data[1] = 0xFF;
 	TxFrame->Data[2] = 0xFF;
	TxFrame->Data[3] = 0xFF;
	TxFrame->Data[4] = 0xFF;
	TxFrame->Data[5] = 0xFF;
	TxFrame->Data[6] = 0xFF;
	
	switch(CMD){
	 
	  case Motor_Enable :
	       TxFrame->Data[7] = 0xFC; 
	   break;
     
		case Motor_Disable :
	       TxFrame->Data[7] = 0xFD; 
     break;
     
		case Motor_Save_Zero_Position :
	       TxFrame->Data[7] = 0xFE; 
		break;
		
		default:
	   break;   
	}
	
   HAL_CAN_AddTxMessage(TxFrame->hcan, &TxFrame->Header, TxFrame->Data, &TxFrame->send_mail_box);

}

void DM_Motor_CAN_TxMessage(CAN_TxFrame_TypeDef *TxFrame,DM_Motor_Info_Typedef *DM_Motor,uint8_t Mode,float Postion, float Velocity, float KP, float KD, float Torque) {
	
	if(Mode > Velocity_Mode) Mode = MIT_Mode;	
	 
	if(Mode == MIT_Mode) {
	
		uint16_t Postion_Tmp,Velocity_Tmp,Torque_Tmp,KP_Tmp,KD_Tmp;
		
		Postion_Tmp  =  float_to_uint(Postion,-P_MAX,P_MAX,16) ;
		Velocity_Tmp =  float_to_uint(Velocity,-V_MAX,V_MAX,12);
		Torque_Tmp = float_to_uint(Torque,-T_MAX,T_MAX,12);
		KP_Tmp = float_to_uint(KP,0,500,12);
		KD_Tmp = float_to_uint(KD,0,5,12);
		TxFrame->Header.StdId = DM_Motor->CANFrameInfo.CAN_ID;
		
		TxFrame->Data[0] = (uint8_t)(Postion_Tmp>>8);
		TxFrame->Data[1] = (uint8_t)(Postion_Tmp);
		TxFrame->Data[2] = (uint8_t)(Velocity_Tmp>>4);
		TxFrame->Data[3] = (uint8_t)((Velocity_Tmp&0x0F)<<4) | (uint8_t)(KP_Tmp>>8);
		TxFrame->Data[4] = (uint8_t)(KP_Tmp);
		TxFrame->Data[5] = (uint8_t)(KD_Tmp>>4);
		TxFrame->Data[6] = (uint8_t)((KD_Tmp&0x0F)<<4) | (uint8_t)(Torque_Tmp>>8);
		TxFrame->Data[7] = (uint8_t)(Torque_Tmp);
	
		HAL_CAN_AddTxMessage(TxFrame->hcan, &TxFrame->Header, TxFrame->Data, &TxFrame->send_mail_box);
	}else if(Mode == Position_Velocity_Mode){
	
		KP = 0; KD = 0; Torque = 0;
	 
      	uint8_t *Postion_Tmp,*Velocity_Tmp;
	   
	   	Postion_Tmp = (uint8_t *)&Postion; 
	   	Velocity_Tmp = (uint8_t *)&Velocity; 
	 
	    TxFrame->Header.StdId = DM_Motor->CANFrameInfo.CAN_ID + 0x100;
		TxFrame->Data[0] = *(Postion_Tmp);
		TxFrame->Data[1] = *(Postion_Tmp + 1);
		TxFrame->Data[2] = *(Postion_Tmp + 2);
		TxFrame->Data[3] = *(Postion_Tmp + 3);
		TxFrame->Data[4] = *(Velocity_Tmp);
		TxFrame->Data[5] = *(Velocity_Tmp + 1);
		TxFrame->Data[6] = *(Velocity_Tmp + 2);
		TxFrame->Data[7] = *(Velocity_Tmp + 3);
		HAL_CAN_AddTxMessage(TxFrame->hcan, &TxFrame->Header, TxFrame->Data, &TxFrame->send_mail_box);

	}else if(Mode == Velocity_Mode){
	
	    Postion = 0;KP = 0; KD = 0; Torque = 0;
	 
      uint8_t *Velocity_Tmp;
	   
	   Velocity_Tmp = (uint8_t *)&Velocity; 
	 
	    TxFrame->Header.StdId = DM_Motor->CANFrameInfo.CAN_ID + 0x200;
		 
		 TxFrame->Data[0] = *(Velocity_Tmp);
		 TxFrame->Data[1] = *(Velocity_Tmp + 1);
		 TxFrame->Data[2] = *(Velocity_Tmp + 2);
		 TxFrame->Data[3] = *(Velocity_Tmp + 3);
		 TxFrame->Data[4] = 0;
		 TxFrame->Data[5] = 0;
		 TxFrame->Data[6] = 0;
		 TxFrame->Data[7] = 0;
		
		 HAL_CAN_AddTxMessage(TxFrame->hcan, &TxFrame->Header, TxFrame->Data, &TxFrame->send_mail_box);
	
	}
	
}


void DM_Motor_Info_Update(uint8_t *Data,DM_Motor_Info_Typedef *DM_Motor)
{
		
	DM_Motor->Data.State = Data[0]>>4;
	DM_Motor->Data.P_int = ((uint16_t)(Data[1]) <<8) | ((uint16_t)(Data[2]));
	DM_Motor->Data.V_int = ((uint16_t)(Data[3]) <<4) | ((uint16_t)(Data[4])>>4);
	DM_Motor->Data.T_int = ((uint16_t)(Data[4]&0xF) <<8) | ((uint16_t)(Data[5]));
	DM_Motor->Data.Torque=  uint_to_float(DM_Motor->Data.T_int,-T_MAX,T_MAX,12);
	DM_Motor->Data.Position=uint_to_float(DM_Motor->Data.P_int,-P_MAX,P_MAX,16);
    DM_Motor->Data.Velocity=uint_to_float(DM_Motor->Data.V_int,-V_MAX,V_MAX,12);
    DM_Motor->Data.Temperature_MOS   = (float)(Data[6]);
	DM_Motor->Data.Temperature_Rotor = (float)(Data[7]);


}
	 





