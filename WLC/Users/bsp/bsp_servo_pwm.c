#include "bsp_servo_pwm.h"
#include "Emm_V5.h"
#include "dm6220_motor.h"
#include "go_m8010_motor.h"

Servos_TypeDef	Servos[Servos_Quantity] ={\
    {Servos_zhuantai_Initial_COMPARE, TIM_CHANNEL_1},    //转台
    {Servos_zhuanpan_Initial_COMPARE, TIM_CHANNEL_2},    //转盘
    {Servos_jiazhua_Initial_COMPARE , TIM_CHANNEL_3},    //夹爪
};

/// @brief 
/// @param  
void Servos_Init(void)
{
	HAL_TIM_PWM_Start(&htimx_SERVOS, Servos[Servos_jiazhua].Tim_Channel);
	__HAL_TIM_SET_COMPARE(&htimx_SERVOS, Servos[Servos_jiazhua].Tim_Channel, Servos[Servos_jiazhua].COMPARE);
	
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	
	#ifdef Servo_zhuanpan
		HAL_TIM_PWM_Start(&htimx_SERVOS, Servos[Servos_zhuanpan].Tim_Channel);
		__HAL_TIM_SET_COMPARE(&htimx_SERVOS, Servos[Servos_zhuanpan].Tim_Channel, Servos[Servos_zhuanpan].COMPARE);
	#endif

	#ifdef Servo_zhuantai
		HAL_TIM_PWM_Start(&htimx_SERVOS, Servos[Servos_zhuantai].Tim_Channel);
		__HAL_TIM_SET_COMPARE(&htimx_SERVOS, Servos[Servos_zhuantai].Tim_Channel, Servos[Servos_zhuantai].COMPARE);
	#endif

	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_INIT);
		vTaskDelay(100);
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_fangzhi);
	#endif

	#ifdef DM_MOTOR
		DM_Motor_Command(&CAN1TxFrame, 0x01, Motor_Enable);
		vTaskDelay(10);
		DM6220_motor_Servos(DM6220_MOTOR_POSTION_RED);
	#endif
}

void Servos_Set(uint8_t num, uint16_t COMPARE)
{
	__HAL_TIM_SET_COMPARE(&htimx_SERVOS, Servos[num].Tim_Channel, COMPARE);
}

/// @brief 抓取准备
/// @param  空
void Servos_zhuaqu_preparation(void)
{
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
	
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuaqu_prepare_pos, 1, 0);vTaskDelay(300);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_zhuaqu_COMPARE);
	#endif

	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_zhuaqu);
	#endif 
	
}

/// @brief 扫码准备
/// @param  空
void Servos_saoma_preparation(void) {
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
	
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuaqu_prepare_pos, 1, 0);vTaskDelay(100);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_zhuaqu_COMPARE);
	#endif

	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_zhuaqu);
	#endif 

	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_saoma_prepare_pos, 1, 0);
}


void Servos_fangzhi_preparation(void)
{
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_fangzhi_COMPARE);
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, 2000, 1, 0);vTaskDelay(1000);
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_fangzhi_pos, 1, 0);vTaskDelay(500);
}

/// @brief 舵机抓取动组
/// @param color 抓取颜色
/// @param location 车位置
void Servos_zhuaqu(uint8_t color, car_taskTypeDef location)
{
	//----------------------------------------------------------//
	if (location == grab_yuanliaoqu)
	{
		Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);vTaskDelay(500);
	}
	
	switch (color)
	{
		#ifdef Servo_zhuanpan
			case 1:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_1_COMPARE); break;
			case 2:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_2_COMPARE); break;
			case 3:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_3_COMPARE); break;
		#endif

		#ifdef DM_MOTOR
			case 1:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_RED); break;
			case 2:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_GREEN); break;
			case 3:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_BLUE); break;
		#endif
	}
	if (location == grab_yuanliaoqu)
	{
		Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_YuanLiaoQu_zhuaqu_pos, 1, 0);vTaskDelay(300);
	}
	else
	{
		Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_Processing_zhuaqu_pos, 1, 0);vTaskDelay(400);
	}
	
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_bihe_COMPARE);vTaskDelay(250);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);vTaskDelay(300);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_fangzhi_COMPARE);vTaskDelay(1000);
	#endif

	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_fangzhi);
	#endif
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuanpan_fangzhi_pos, 1, 0);vTaskDelay(300);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);
}

/// @brief 舵机放置动作组
/// @param color 放置颜色
void Servos_fangzhi(uint8_t color)
{
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuaqu_prepare_pos, 1, 0);vTaskDelay(500);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_fangzhi_COMPARE);
	#endif

	switch (color)
	{
		#ifdef Servo_zhuanpan
			case 1:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_1_COMPARE); break;
			case 2:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_2_COMPARE); break;
			case 3:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_3_COMPARE); break;
		#endif

		#ifdef DM_MOTOR
			case 1:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_RED); break;
			case 2:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_GREEN); break;
			case 3:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_BLUE); break;
		#endif
	}
	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_fangzhi);
	#endif

	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuanpan_zhuaqu_pos, 1, 0);vTaskDelay(350);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_bihe_COMPARE);vTaskDelay(200);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);vTaskDelay(300);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_zhuaqu_COMPARE);vTaskDelay(1500);
	#endif

	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_zhuaqu);
	#endif
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_Processing_fangzhi_pos, 1, 0);vTaskDelay(500);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);
}

/// @brief 码垛放置
/// @param color 颜色
void Servos_fangzhi_a(uint8_t color)
{	
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuaqu_prepare_pos, 1, 0);vTaskDelay(500);
//	#ifdef Servo_zhuantai
//		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_fangzhi_COMPARE);
//	#endif

//	switch (color)
//	{
//		#ifdef Servo_zhuanpan
//			case 1:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_1_COMPARE); break;
//			case 2:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_2_COMPARE); break;
//			case 3:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_3_COMPARE); break;
//		#endif

//		#ifdef DM_MOTOR
//			case 1:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_RED); break;
//			case 2:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_GREEN); break;
//			case 3:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_BLUE); break;
//		#endif
//	}

//	#ifdef GO_M8010_MOTOR
//	go_m8010_motor_set(GO_M8010_MOTOR_POSTION_fangzhi);
//	#endif
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(1500);
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuanpan_zhuaqu_pos, 1, 0);vTaskDelay(300);
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_bihe_COMPARE);vTaskDelay(500);
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);vTaskDelay(300);
//	#ifdef Servo_zhuantai
//		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_zhuaqu_COMPARE);vTaskDelay(1500);
//	#endif

//	#ifdef GO_M8010_MOTOR
//		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_zhuaqu);
//	#endif
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_Processing_fangzhi_pos+5600, 1, 0);vTaskDelay(500);
//	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
//	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuaqu_prepare_pos, 1, 0);

	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuaqu_prepare_pos, 1, 0);vTaskDelay(500);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_fangzhi_COMPARE);
	#endif

	switch (color)
	{
		#ifdef Servo_zhuanpan
			case 1:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_1_COMPARE); break;
			case 2:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_2_COMPARE); break;
			case 3:	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, Servos_zhuan_3_COMPARE); break;
		#endif

		#ifdef DM_MOTOR
			case 1:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_RED); break;
			case 2:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_GREEN); break;
			case 3:	DM6220_motor_Servos(DM6220_MOTOR_POSTION_BLUE); break;
		#endif
	}
	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_fangzhi);
	#endif

	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_zhuanpan_zhuaqu_pos, 1, 0);vTaskDelay(300);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_bihe_COMPARE);vTaskDelay(200);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);vTaskDelay(300);
	#ifdef Servo_zhuantai
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, Servos_zhuantai_zhuaqu_COMPARE);vTaskDelay(1500);
	#endif

	#ifdef GO_M8010_MOTOR
		go_m8010_motor_set(GO_M8010_MOTOR_POSTION_zhuaqu);
	#endif
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_Processing_fangzhi_pos +5600, 1, 0);vTaskDelay(500);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Servos_jiazhua_zhangkai_COMPARE);vTaskDelay(200);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_shangsheng_pos, 1, 0);
}

void DM6220_motor_Servos(fp32 Postion) {
	DM_Motor_CAN_TxMessage(&CAN1TxFrame, &DM_6220_Motor, Position_Velocity_Mode, Postion, DM6220_MOTOR_SPEED,0,0,0);
}


