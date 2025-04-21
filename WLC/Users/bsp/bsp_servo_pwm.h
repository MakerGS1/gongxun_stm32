#ifndef BSP_SERVO_PWM_H
#define BSP_SERVO_PWM_H

#include "main.h"
#include "chassis_task.h"
#include "tim.h"

/*电机选择*/
// #define Servo_zhuanpan	//转盘舵机
#define DM_MOTOR		//转盘达妙电机

//#define Servo_zhuantai	//转台舵机
#define GO_M8010_MOTOR  //转台宇树电机

#define Servos_Quantity			3		//舵机数量
#define Servos_zhuantai			0		//转台舵机编号
#define Servos_zhuanpan			1		//转盘舵机编号
#define Servos_jiazhua			2		//夹爪舵机编号
#define htimx_SERVOS			htim3		//定时器地址

/*初始角度设置*/
#define Servos_zhuantai_Initial_COMPARE		2130		//转台
#define Servos_zhuanpan_Initial_COMPARE		1500		//转盘
#define Servos_jiazhua_Initial_COMPARE		1500		//夹爪

#define Servos_zhuantai_zhuaqu_COMPARE		2130		//转台抓取
#define Servos_zhuantai_fangzhi_COMPARE		850			//转台放置

#define Servos_zhuan_1_COMPARE				1550		//转盘红
#define Servos_zhuan_2_COMPARE				2388		//转盘绿
#define Servos_zhuan_3_COMPARE				612			//转盘蓝

#define Servos_jiazhua_bihe_COMPARE			750		//夹爪闭合
#define Servos_jiazhua_zhangkai_COMPARE		1800		//夹爪张开

#define Huagui_speed 						800		
#define Huagui_acc 							250		
	
#define Huagui_init_pos      				13600
#define Huagui_shangsheng_pos 			    Huagui_init_pos		
#define Huagui_zhuaqu_prepare_pos		    Huagui_init_pos
#define Huagui_saoma_prepare_pos 			Huagui_init_pos-10600
// #define Huagui_YuanLiaoQu_zhuaqu_pos 		Huagui_init_pos-5100	//原料区滑轨抓取下降高度	
// #define Huagui_Processing_zhuaqu_pos 		1000	//加工区滑轨抓取下降高度	
// #define Huagui_Processing_fangzhi_pos 		30		//加工区滑轨放置下降高度	
// #define Huagui_zhuanpan_fangzhi_pos 		10800	
// #define Huagui_zhuanpan_zhuaqu_pos 			10000
#define Huagui_YuanLiaoQu_zhuaqu_pos 		Huagui_init_pos-5700	//原料区滑轨抓取下降高度	
#define Huagui_Processing_zhuaqu_pos 		Huagui_init_pos-12600	//加工区滑轨抓取下降高度	
#define Huagui_Processing_fangzhi_pos 		Huagui_init_pos-12950		//加工区滑轨放置下降高度	
#define Huagui_zhuanpan_fangzhi_pos 		Huagui_init_pos-2800	
#define Huagui_zhuanpan_zhuaqu_pos 			Huagui_init_pos-3800


/*达妙电机*/
#define PI 						3.141593f	//圆周率
#define DM6220_MOTOR_SPEED		1.8f*PI		//达妙电机速度，单位：rad/s

#define DM6220_MOTOR_POSTION_RED		0.0f*PI		//转盘红
#define DM6220_MOTOR_POSTION_GREEN		2.0f*PI/3	//转盘绿
#define DM6220_MOTOR_POSTION_BLUE		4.0f*PI/3	//转盘蓝

/*宇树电机*/
#define GO_M8010_MOTOR_POSTION_INIT			3.14f		//电机初始位置，单位：rad
#define GO_M8010_MOTOR_POSTION_zhuaqu		5.0f		//电机抓取位置，单位：rad
#define GO_M8010_MOTOR_POSTION_fangzhi		-15.0f+0.1f		//电机放置位置，单位：rad



typedef enum
{
	OK,
	Waiting,
} Servos_StateTypeDef;


typedef struct {
	 Servos_StateTypeDef Servos_State;
} Servos_Preparation_StateTypeDef;

extern Servos_Preparation_StateTypeDef	Servos_Preparation_State ;


typedef struct {
	uint32_t    COMPARE;       // 比较值
	uint32_t    Tim_Channel;    // 定时器通道
} Servos_TypeDef;
extern Servos_TypeDef	Servos[Servos_Quantity] ;

void Servos_Init(void);
void Servos_Set(uint8_t num, uint16_t COMPARE);
void Servos_zhuaqu(uint8_t color, car_taskTypeDef location);
void Servos_fangzhi(uint8_t color);
void Servos_fangzhi_a(uint8_t color);

void Servos_zhuaqu_preparation(void);
void Servos_fangzhi_preparation(void);

void DM6220_motor_Servos(fp32 Postion);

void Servos_saoma_preparation(void);


#endif
