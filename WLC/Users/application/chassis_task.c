#include "chassis_task.h"
#include "cmsis_os.h"
#include "Emm_V5.h"
#include "math.h"
#include "bsp_servo_pwm.h"
#include "go_m8010_motor.h"

#define ABS(x) ((x) > 0 ? (x) : -(x))

chassis_TypeDef chassis;

#define MODE 8

static void chassis_init(chassis_TypeDef *chassis_init);
static void chassis_vector_to_mecanum_wheel_speed(const fp32 vx_set, const fp32 vy_set, const fp32 wz_set, fp32 wheel_speed[4]);
static void chassis_reset_pos_to_zero(chassis_TypeDef *chassis_to_zero);
static void chassis_en_control(chassis_TypeDef *chassis_en, bool state);
static void chassis_vel_control(chassis_TypeDef *chassis_vel, fp32 vx_set, fp32 vy_set, fp32 vz_set);
static void chassis_stop_now(chassis_TypeDef *chassis_vel);
static void chassis_read_sys_params(chassis_TypeDef *chassis_vel, SysParams_t s);
static void chassis_motor_pos_control(chassis_TypeDef *chassis_pos_control, uint8_t addr, int16_t vel, uint8_t acc, uint32_t clk);
void chassis_pos_control(chassis_TypeDef *chassis_pos_control, int32_t Tar_X, int32_t Tar_Y, int16_t Speed, uint16_t Car_ACC);
void chassis_pos_control_a(chassis_TypeDef *chassis_pos_control_a, int32_t Tar_X, int32_t Tar_Y, int16_t Speed, uint16_t Car_ACC);

/// @brief 底盘控制任务
/// @param argument 空
void Chassis_Task(void *argument)
{
	chassis_init(&chassis);

	chassis.car_task = scan_the_QR_code;//发送扫码指令
//	chassis.car_task = put_processing;//发送扫码指令
//	 chassis.RGB[0] = 1;
//	 chassis.RGB[1] = 2;
//	 chassis.RGB[2] = 3;
//	 chassis.RGB[3] = 3;
//	 chassis.RGB[4] = 2;
//	 chassis.RGB[5] = 1;
//	
//	car_put(&chassis, put_processing, 1, 0);//第一趟粗加工区

#if MODE == 1 //原料区抓取测试
	 chassis.RGB[0] = 3;
	 chassis.RGB[1] = 1;
	 chassis.RGB[2] = 2;
	 chassis.RGB[3] = 3;
	 chassis.RGB[4] = 2;
	 chassis.RGB[5] = 1;
	car_grab(&chassis, 1);//第一趟抓取
#elif MODE == 2 //色环放置测试
	car_put(&chassis, put_processing, 1, 0);//第一趟粗加工区
#elif MODE == 3 //码垛测试
	car_put(&chassis, put_staging, 2, -630);//第二次放置暂存区
#elif MODE == 5 //原料区升降台高度测试
	Servos_zhuaqu_preparation();
	Servos_zhuaqu(Red, grab_yuanliaoqu);
#elif MODE == 6 //色环放置升降台高度测试
	Servos_zhuaqu_preparation();
	Servos_fangzhi(Red);
#elif MODE == 7 //码垛放置升降台高度测试
Servos_zhuaqu_preparation();
Servos_fangzhi_a(Red);
#elif MODE == 8
	led(1);

	while (chassis.start != 1)
		vTaskDelay(20);
	Servos_saoma_preparation();	
	car_y_pos(-360, 0.4, 1, 0);
	car_x_pos(2.6 * 360, 0.4, 1, 0);
	car_x_pos(3.5 * 360, 0.4, 1, 0);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_init_pos, 1, 0);
	car_y_pos(110, 0.4, 1, 0);//向前进入原料区
	car_grab(&chassis, 1);//第一趟抓取
	chassis.car_task = put_processing;//第一趟粗加工区命令发送
	vTaskDelay(300);
	car_y_pos(-90, 0.4, 1, 0);//向后退出原料区

	car_zhixing_guaiwan_zhixing(-90-1*0.3725, -300, -6.15 * 360, -0.4, -0.4, 1, -180-2*0.3725);
	car_put(&chassis, put_processing, 1, -180-2*0.3725);//第一趟粗加工区
	Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
	chassis.car_task = put_staging;//第一趟暂存区命令发送
	car_y_pos(-90, 0.4, 1, -180-2*0.3725);//向后退出加工区

	car_zhixing_guaiwan_zhixing(-270-3*0.3725, (-2.5 * 360) + chassis.pos_compensate*1.8/16, -2.5 * 360, -0.4, -0.4, 1, -270-3*0.3725);
	car_y_pos(90, 0.4, 1, -270-3*0.3725);//向前进入区
	car_put(&chassis, put_staging, 1, -270-3*0.3725);//第一次放置暂存区
	vTaskDelay(300);
	Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
	chassis.car_task = grab_yuanliaoqu;//第二趟抓取命令发送

	car_y_pos(-90, 0.4, 1, -270-3*0.3725);//向后退出暂存区
	car_zhixing_guaiwan_zhixing(-360-4*0.3725, (-2.7 * 360) + chassis.pos_compensate*1.8/16, -0.8 * 360, -0.4, -0.4, 1, -360-4*0.3725);



	car_y_pos(120, 0.4, 1, -360-4*0.3725);//向前进入原料区
	car_grab(&chassis, 2);//第二趟抓取
	chassis.car_task = put_processing;//趟粗加工区命令发送

	car_y_pos(-90, 0.4, 1, -360-4*0.3725);//向后进入原料区
	car_zhixing_guaiwan_zhixing(-450-5*0.3725, -290, -6.18 * 360, -0.4, -0.4, 1, -540-6*0.3725);
	car_put(&chassis, put_processing, 2, -540-6*0.3725);//第二趟粗加工区
	vTaskDelay(300);
	Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
	chassis.car_task = maduo;//第二趟暂存区命令发送
	car_y_pos(-90, 0.4, 1, -540-6*0.3725);//向后退出加工区

	car_zhixing_guaiwan_zhixing(-630-7*0.3725, (-2.5 * 360) + chassis.pos_compensate*1.8/16, -2.5 * 360, -0.4, -0.4, 1, -630-7*0.3725);
	car_y_pos(90, 0.4, 1, -630-7*0.3725);//向前进入暂存区
	car_put(&chassis, put_staging, 2, -630-7*0.3725);//第二次放置暂存区
	vTaskDelay(300);
	Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
	//chassis.car_task = grab_yuanliaoqu;//第二趟抓取命令发送
	car_y_pos(-90, 0.4, 1, -630-7*0.3725);//向后退出暂存区
	car_zhixing_guaiwan_zhixing(-720-8*0.3725, (-2.7 * 360) + chassis.pos_compensate*1.8/16, -6.8 * 360, -0.4, -0.4, 1, -720-8*0.3725);
	car_y_pos(400, 0.4, 1, -720-8*0.3725);//向后退出暂存区

#endif


	while (1)
	{
		vTaskDelay(10);
	}
/*-----测试高度---------------------------------------------------------------------*/

	//开始
	Servos_zhuaqu_preparation();
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, 3000, 1, 0);
	car_move(-200*3200/248, 0);//向左1
	car_move(0, 650*3200/248);//向前2
	car_move(0, (1480-650)*3200/248);//向前2
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_init_pos, 1, 0);
	car_move(80*3200/248, 0);//向右进入原料区3
	car_turn(0);
	car_grab(&chassis, 1);//第一趟抓取
	chassis.car_task = put_processing;//第一趟粗加工区命令发送
	
	while (1)
	{
		vTaskDelay(10);
	}
	
	car_move(-120*3200/248, 0);//向左4
	car_turn(180);
	car_move(0 ,450*3200/248);//先前进入路口5
	car_move(1800*3200/248, 0);//向右进加工区6
	car_put(&chassis, put_processing, 1, 0);//第一趟粗加工区
	chassis.car_task = put_staging;//第一趟暂存区命令发送
	car_move(-120*3200/248, 0);//向左
	car_move(0, -850*3200/248 + chassis.pos_compensate);//向后进入路口7
	car_turn(90);
	car_move(0, -850*3200/248);//向后进入暂存区8
	car_put(&chassis, put_staging, 1, 0);//第一次放置暂存区
	chassis.car_task = grab_yuanliaoqu;//第二趟抓取命令发送
	car_move(-120*3200/248, 0);//向左
	car_move(0, -900*3200/248 + chassis.pos_compensate);////向后进入路口9
	car_turn(0);
	car_move(0, -400*3200/248);//向后进入原料区10
	car_move(80*3200/248, 0);//向右进入原料区3

	//第二趟
	car_grab(&chassis, 2);//第二趟原料区抓取
	chassis.car_task = put_processing;//第二趟粗加工区命令发送
	car_move(-120*3200/248, 0);//向左11
	car_turn(180);
	car_move(0 ,450*3200/248);//先前进入路口12
	car_move(1800*3200/248, 0);//向右进加工区13
	car_put(&chassis, put_processing, 2, 0);//第二趟粗加工区
	chassis.car_task = maduo;//第二趟暂存区码垛命令发送
	car_move(-120*3200/248, 0);//向左
	car_move(0, -850*3200/248 + chassis.pos_compensate);//向后进入路口14
	car_turn(90);
	car_move(0, -850*3200/248);//向后进入暂存区15
	car_put(&chassis, put_staging, 2, 0);//第二趟码垛
	car_move(-120*3200/248, 0);//向左
	//空
	car_move(0, -900*3200/248 + chassis.pos_compensate);////向后进入路口16
	car_turn(0);
	car_move(0, -2000*3200/248);//向后进入原料区17
	car_move(150*3200/248, 0);

	while (1)
	{
		vTaskDelay(10);
	}
}

/// @brief 初始化
/// @param chassis_init "chassis_TypeDef"指针
static void chassis_init(chassis_TypeDef *chassis_init)
{
	chassis_stop_now(chassis_init);
	chassis_en_control(chassis_init, true);
	chassis_reset_pos_to_zero(chassis_init);
//	Emm_V5_Origin_Trigger_Return(5, 2, 0);
//	vTaskDelay(8000);
	Emm_V5_Pos_Control(5, 1, Huagui_speed, Huagui_acc, Huagui_init_pos, 1, 0);vTaskDelay(800);
	Servos_Init();

	const static fp32 car_turn_pid[3] = {CAR_TURN_PID_KP, CAR_TURN_PID_KI, CAR_TURN_PID_KD};
	PID_init(&chassis_init->car_turn_pid, PID_POSITION, car_turn_pid, CAR_TURN_PID_MAX_OUT, CAR_TURN_PID_MAX_IOUT);

	const static fp32 car_put_adjust_pid[3] = {CAR_PUT_ADJUST_PID_KP, CAR_PUT_ADJUST_PID_KI, CAR_PUT_ADJUST_PID_KD};
	PID_init(&chassis_init->car_put_adjust_pid, PID_POSITION, car_put_adjust_pid, CAR_PUT_ADJUST_PID_MAX_OUT, CAR_PUT_ADJUST_PID_MAX_IOUT);

	const static fp32 car_grab_adjust_x_pid[3] = {CAR_GRAB_ADJUST_X_PID_KP, CAR_GRAB_ADJUST_X_PID_KI, CAR_GRAB_ADJUST_X_PID_KD};
	PID_init(&chassis_init->car_grab_adjust_x_pid, PID_POSITION, car_grab_adjust_x_pid, CAR_GRAB_ADJUST_X_PID_MAX_OUT, CAR_GRAB_ADJUST_X_PID_MAX_IOUT);
	
	const static fp32 car_grab_adjust_y_pid[3] = {CAR_GRAB_ADJUST_Y_PID_KP, CAR_GRAB_ADJUST_Y_PID_KI, CAR_GRAB_ADJUST_Y_PID_KD};
	PID_init(&chassis_init->car_grab_adjust_y_pid, PID_POSITION, car_grab_adjust_y_pid, CAR_GRAB_ADJUST_Y_PID_MAX_OUT, CAR_GRAB_ADJUST_Y_PID_MAX_IOUT);

	const static fp32 car_line_pid[3] = {CAR_LINE_PID_KP, CAR_LINE_PID_KI, CAR_LINE_PID_KD};
	PID_init(&chassis_init->car_line_pid, PID_POSITION, car_line_pid, CAR_LINE_PID_MAX_OUT, CAR_LINE_PID_MAX_IOUT);

	const static fp32 car_pos_pid[3] = {CAR_POS_PID_KP, CAR_POS_PID_KI, CAR_POS_PID_KD};
	PID_init(&chassis_init->car_pos_pid, PID_POSITION, car_pos_pid, CAR_POS_PID_MAX_OUT, CAR_POS_PID_MAX_IOUT);
}

/**
 * @brief          四个麦轮速度是通过三个参数计算出来的
 * @param[in]      vx_set: 纵向速度
 * @param[in]      vy_set: 横向速度
 * @param[in]      wz_set: 旋转速度
 * @param[out]     wheel_speed: 四个麦轮速度(单位RPM)
 * @retval         none
 */
static void chassis_vector_to_mecanum_wheel_speed(const fp32 vx_set, const fp32 vy_set, const fp32 wz_set, fp32 wheel_speed[4])
{
	wheel_speed[LF_WHEEL] = (vx_set - vy_set - wz_set * (0.210f)) * RAD_TO_RPM; // 左前
	wheel_speed[RF_WHEEL] = (vx_set + vy_set + wz_set * (0.210f)) * RAD_TO_RPM; // 右前
	wheel_speed[LR_WHEEL] = (vx_set + vy_set - wz_set * (0.210f)) * RAD_TO_RPM; // 左后
	wheel_speed[RR_WHEEL] = (vx_set - vy_set + wz_set * (0.210f)) * RAD_TO_RPM; // 右后
}

/**
 * @brief			四轮位置清零
 * @param			chassis_to_zero chassis_TypeDef变量指针
 */
static void chassis_reset_pos_to_zero(chassis_TypeDef *chassis_to_zero)
{
	Emm_V5_Reset_CurPos_To_Zero(1);
	Emm_V5_Reset_CurPos_To_Zero(2);
	Emm_V5_Reset_CurPos_To_Zero(3);
	Emm_V5_Reset_CurPos_To_Zero(4);
}

/**
 * @brief			底盘电机使能设置
 * @param			chassis_en 	:"chassis_TypeDef"变量指针
 * @param			state	 	:使能状态     ，true为使能电机，false为关闭电机
 */
static void chassis_en_control(chassis_TypeDef *chassis_en, bool state)
{
	for (uint8_t i = 0; i < 4; i++)
	{
		Emm_V5_En_Control(i + 1, state, true);
	}
	Emm_V5_Synchronous_motion(0);
}

/**
 * @brief			底盘速度控制
 * @param			chassis_en 	:"chassis_TypeDef"变量指针
 * @param			state	 	:使能状态     ，true为使能电机，false为关闭电机
 */
static void chassis_vel_control(chassis_TypeDef *chassis_vel, fp32 vx_set, fp32 vy_set, fp32 vz_set)
{
	fp32 wheel_speed[4];
	bool wheel_dir[4];

	/*车整体速度分解四轮速度*/
	chassis_vector_to_mecanum_wheel_speed(vx_set, vy_set, vz_set, wheel_speed);

	for (uint8_t i = 0; i < 4; i++)
	{
		if (i == 0 || i == 2)
		{
			if (wheel_speed[i] >= 0)
				wheel_dir[i] = 0;
			else
				wheel_dir[i] = 1;
			// wheel_dir[i] = 0;
		}
		else
		{
			if (wheel_speed[i] >= 0)
				wheel_dir[i] = 1;
			else
				wheel_dir[i] = 0;
			// wheel_dir[i] = 1;
		}

		Emm_V5_Vel_Control(i + 1, wheel_dir[i], ABS(wheel_speed[i]), 0, true);
	}
	Emm_V5_Synchronous_motion(0);
}

static void chassis_stop_now(chassis_TypeDef *chassis_vel)
{

	for (uint8_t i = 0; i < 4; i++)
	{
		Emm_V5_Stop_Now(i + 1, true);
	}
	Emm_V5_Synchronous_motion(0);
}

static void chassis_read_sys_params(chassis_TypeDef *chassis_vel, SysParams_t s)
{
	switch (s)
	{
	case S_CPOS:
		for (uint8_t i = 0; i < 4; i++)
		{
			Emm_V5_Read_Sys_Params(i + 1, S_CPOS);
		}
		break;

	case S_VEL:
		for (uint8_t i = 0; i < 4; i++)
		{
			Emm_V5_Read_Sys_Params(i + 1, S_VEL);
		}
		break;

	default:
		break;
	}
}

/// @brief 底盘单个电机控制
/// @param chassis_pos_control "chassis_TypeDef"指针
/// @param addr 电机地址
/// @param vel 速度
/// @param acc 加速度
/// @param clk 脉冲数
static void chassis_motor_pos_control(chassis_TypeDef *chassis_pos_control, uint8_t addr, int16_t vel, uint8_t acc, uint32_t clk)
{
	bool wheel_dir;
	if (addr == 1 || addr == 3)
	{
		if (vel >= 0)
			wheel_dir = 0;
		else
			wheel_dir = 1;
	}
	else
	{
		if (vel >= 0)
			wheel_dir = 1;
		else
			wheel_dir = 0;
	}

	Emm_V5_Pos_Control(addr, wheel_dir, ABS(vel), acc, clk, false, true);
}

/// @brief 
/// @param chassis_pos_control 
/// @param Tar_X 
/// @param Tar_Y 
/// @param Speed 
/// @param Car_ACC 
void chassis_pos_control(chassis_TypeDef *chassis_pos_control, int32_t Tar_X, int32_t Tar_Y, int16_t Speed, uint16_t Car_ACC)
{
	int32_t V1, V2;
	V2 = Speed * ABS(Tar_Y - Tar_X) / (1.4 * sqrt(Tar_X * Tar_X + Tar_Y * Tar_Y));
	V1 = Speed * ABS(Tar_Y + Tar_X) / (1.4 * sqrt(Tar_X * Tar_X + Tar_Y * Tar_Y));
	if (Tar_X + Tar_Y >= 0)
	{
		chassis_motor_pos_control(chassis_pos_control, 1, V1, Car_ACC, Tar_X + Tar_Y);
		chassis_motor_pos_control(chassis_pos_control, 4, V1, Car_ACC, Tar_X + Tar_Y);
	}
	else
	{
		chassis_motor_pos_control(chassis_pos_control, 1, -V1, Car_ACC, -(Tar_X + Tar_Y));
		chassis_motor_pos_control(chassis_pos_control, 4, -V1, Car_ACC, -(Tar_X + Tar_Y));
	}
	if (Tar_Y - Tar_X >= 0)
	{
		chassis_motor_pos_control(chassis_pos_control, 2, V2, Car_ACC, Tar_Y - Tar_X);
		chassis_motor_pos_control(chassis_pos_control, 3, V2, Car_ACC, Tar_Y - Tar_X);
	}
	else
	{
		chassis_motor_pos_control(chassis_pos_control, 2, -V2, Car_ACC, Tar_X - Tar_Y);
		chassis_motor_pos_control(chassis_pos_control, 3, -V2, Car_ACC, Tar_X - Tar_Y);
	}
	Emm_V5_Synchronous_motion(0);
}

// 绝对位置闭环
void chassis_pos_control_a(chassis_TypeDef *chassis_pos_control_a, int32_t Tar_X, int32_t Tar_Y, int16_t Speed, uint16_t Car_ACC)
{
	int32_t Go_X, Go_Y;
	Go_X = Tar_X - chassis_pos_control_a->car_now_x;
	Go_Y = Tar_Y - chassis_pos_control_a->car_now_y;
	chassis_pos_control_a->car_now_x = Tar_X;
	chassis_pos_control_a->car_now_y = Tar_Y;
	int32_t V1, V2;
	V2 = Speed * ABS(Go_Y - Go_X) / (1.4 * sqrt(Go_X * Go_X + Go_Y * Go_Y));
	V1 = Speed * ABS(Go_Y + Go_X) / (1.4 * sqrt(Go_X * Go_X + Go_Y * Go_Y));
	if (Go_X + Go_Y >= 0)
	{
		chassis_motor_pos_control(chassis_pos_control_a, 1, V1, Car_ACC, Go_X + Go_Y);
		chassis_motor_pos_control(chassis_pos_control_a, 4, V1, Car_ACC, Go_X + Go_Y);
	}
	else
	{
		chassis_motor_pos_control(chassis_pos_control_a, 1, -V1, Car_ACC, -(Go_X + Go_Y));
		chassis_motor_pos_control(chassis_pos_control_a, 4, -V1, Car_ACC, -(Go_X + Go_Y));
	}
	if (Go_Y - Go_X >= 0)
	{
		chassis_motor_pos_control(chassis_pos_control_a, 2, V2, Car_ACC, Go_Y - Go_X);
		chassis_motor_pos_control(chassis_pos_control_a, 3, V2, Car_ACC, Go_Y - Go_X);
	}
	else
	{
		chassis_motor_pos_control(chassis_pos_control_a, 2, -V2, Car_ACC, Go_X - Go_Y);
		chassis_motor_pos_control(chassis_pos_control_a, 3, -V2, Car_ACC, Go_X - Go_Y);
	}
	Emm_V5_Synchronous_motion(0);
}

/// @brief 直行、拐弯和直行连续运行
/// @param guaiwan_angle 拐弯角度,例右转90, 角度为-90
/// @param first_pos 第一次位置
/// @param second_pos 第二次位置
/// @param first_vel 第一次速度
/// @param second_vel 第二次速度
/// @param xuanzhuan_flag 完成后是否旋转 false为不选旋转，true为选旋转
/// @param last_angle 最终角度
void car_zhixing_guaiwan_zhixing(fp32 guaiwan_angle, fp32 first_pos, fp32 second_pos, fp32 first_vel, fp32 second_vel, bool xuanzhuan_flag,  fp32 last_angle) {

	guaiwan_angle = data_conversion(guaiwan_angle);
	last_angle = data_conversion(last_angle);
	//第一次直行
	while (1) {
		chassis_vel_control(&chassis, first_vel, 0, 
		PID_calc(&chassis.car_line_pid, chassis.accumulated_angle, chassis.target_angle));

		Emm_V5_Read_Sys_Params(1, S_CPOS);

		if (Motor_Cur_Pos <= first_pos) {
			Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
			break;
		}
	}

	//拐弯速度赋值
	fp32 wheel_speed[4];
	bool wheel_dir[4];
	chassis_vector_to_mecanum_wheel_speed(first_vel * 1.5f, 0, 0, wheel_speed);
	wheel_speed[0] = 0;
	wheel_speed[2] = 0;
 	for (uint8_t i = 0; i < 4; i++) {
		if (i == 0 || i == 2) {
			if (wheel_speed[i] >= 0)
				wheel_dir[i] = 0;
			else
				wheel_dir[i] = 1;
		} else {
			if (wheel_speed[i] >= 0)
				wheel_dir[i] = 1;
			else
				wheel_dir[i] = 0;
		}

		Emm_V5_Vel_Control(i + 1, wheel_dir[i], ABS(wheel_speed[i]), 0, true);
	}
	Emm_V5_Synchronous_motion(0);

	//等待拐到指定角度
	while (1) {
		// vTaskDelay(1);
		if (chassis.accumulated_angle <= guaiwan_angle) {
			chassis.target_angle = guaiwan_angle;
			break;
		}
	}

	const static fp32 car_pos_pid[3] = {CAR_POS_PID_KP, CAR_POS_PID_KI, CAR_POS_PID_KD};
	PID_init(&chassis.car_pos_pid, PID_POSITION, car_pos_pid, ABS(second_vel), CAR_POS_PID_MAX_IOUT);
	//第二次直行
	while (1) {
		chassis_vel_control(&chassis, PID_calc(&chassis.car_pos_pid, Motor_Cur_Pos, second_pos), 0, 
									  PID_calc(&chassis.car_line_pid, chassis.accumulated_angle, chassis.target_angle));
		Emm_V5_Read_Sys_Params(1, S_CPOS);

		if (Motor_Cur_Pos <= second_pos + CAR_POS_ERROR && Motor_Cur_Pos >= second_pos - CAR_POS_ERROR)
		{
			if (xuanzhuan_flag) {
				car_turn(last_angle);
				Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
				chassis.target_angle = last_angle;
			} 

			Emm_V5_Reset_CurPos_To_Zero(1); // 位置清零
			break;
		}
	}
}

/// @brief x位置模式前后，位置来源于第一个轮子位置
/// @param pos 直行距离
/// @param vel 速度
/// @param xuanzhuan_flag 完成后是否旋转 false为不选旋转，true为选旋转
/// @param last_angle 最终角度角度
void car_x_pos(fp32 pos, fp32 vel, bool xuanzhuan_flag, fp32 last_angle) {

	last_angle = data_conversion(last_angle);

	const static fp32 car_pos_pid[3] = {CAR_POS_PID_KP, CAR_POS_PID_KI, CAR_POS_PID_KD};
	PID_init(&chassis.car_pos_pid, PID_POSITION, car_pos_pid, vel, CAR_POS_PID_MAX_IOUT);

	while (1) {
		chassis_vel_control(&chassis, PID_calc(&chassis.car_pos_pid, Motor_Cur_Pos, pos), 0, 
									  PID_calc(&chassis.car_line_pid, chassis.accumulated_angle, chassis.target_angle));
		Emm_V5_Read_Sys_Params(1, S_CPOS);

		if (Motor_Cur_Pos <= pos + CAR_POS_ERROR && Motor_Cur_Pos >= pos - CAR_POS_ERROR)
		{
			if (xuanzhuan_flag) car_turn(last_angle);

			chassis_stop_now(&chassis);
			Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
			break;
		}
	}
}

/// @brief x位置模式左右，位置来源于第一个轮子位置
/// @param pos 直行距离
/// @param vel 速度
/// @param xuanzhuan_flag 完成后是否旋转 false为不选旋转，true为选旋转
/// @param last_angle 最终角度角度
void car_y_pos(fp32 pos, fp32 vel, bool xuanzhuan_flag, fp32 last_angle) {

	last_angle = data_conversion(last_angle);
	const static fp32 car_pos_pid[3] = {CAR_POS_PID_KP, CAR_POS_PID_KI, CAR_POS_PID_KD};
	PID_init(&chassis.car_pos_pid, PID_POSITION, car_pos_pid, vel, CAR_POS_PID_MAX_IOUT);

	while (1) {
		chassis_vel_control(&chassis, 0, -PID_calc(&chassis.car_pos_pid, Motor_Cur_Pos, pos), 
									  	 PID_calc(&chassis.car_line_pid, chassis.accumulated_angle, chassis.target_angle));
		Emm_V5_Read_Sys_Params(1, S_CPOS);

		if (Motor_Cur_Pos <= pos + CAR_POS_ERROR && Motor_Cur_Pos >= pos - CAR_POS_ERROR)
		{
			if (xuanzhuan_flag) car_turn(last_angle);

			chassis_stop_now(&chassis);
			Emm_V5_Reset_CurPos_To_Zero(1);//位置清零
			break;
		}
	}
}


/// @brief 车辆相对位置移动(等待移动到目标位置堵塞式)
/// @param x x距离(单位脉冲数)
/// @param y y距离(单位脉冲数)
void car_move(int32_t x, int32_t y)
{
	car_move_set(x, y);

	while (chassis.car_status != STOP)
	{
		vTaskDelay(10);
	}
	vTaskDelay(10);
}

/// @brief 车辆绝对位置移动(等待移动到目标位置堵塞式)
/// @param x x距离(单位脉冲数)
/// @param y y距离(单位脉冲数)
void car_move_a(int32_t x, int32_t y)
{
	car_move_set_a(x, y);

	while (chassis.car_status != STOP)
	{
		vTaskDelay(10);
	}
	vTaskDelay(10);
}

/// @brief 车辆相对位置移动设置
/// @param x x距离(单位脉冲数)
/// @param y y距离(单位脉冲数)
void car_move_set(int32_t x, int32_t y)
{
	chassis_pos_control(&chassis, x, y, CAR_SPEED, CAR_ACC);
	chassis.car_status = RUN;
}

/// @brief 车辆绝对位置移动设置
/// @param x x距离(单位脉冲数)
/// @param y y距离(单位脉冲数)
void car_move_set_a(int32_t x, int32_t y)
{
	chassis_pos_control_a(&chassis, x, y, CAR_SPEED, CAR_ACC);
	chassis.car_status = RUN;
}

/// @brief 车身转向
/// @param angle 转向角度(单位：度)
void car_turn(fp32 angle)
{
	while (1)
	{
		if (angle > chassis.accumulated_angle - CAR_TURN_ANGLE_ERROR && angle < chassis.accumulated_angle + CAR_TURN_ANGLE_ERROR)
		{
			chassis_stop_now(&chassis);
			break;
		}
		else
		{
			chassis_vel_control(&chassis, 0, 0, PID_calc(&chassis.car_turn_pid, chassis.accumulated_angle, angle));
		}
		vTaskDelay(1);
	}
}

/// @brief 原料区抓取物料
/// @param car_grab "chassis_TypeDef"指针
/// @param round 趟数
void car_grab(chassis_TypeDef *car_grab, uint8_t round)
{
	if (round == 1)
	{
		Servos_zhuaqu_preparation();
		car_adjust(&chassis, grab_yuanliaoqu, 1);
		for (uint8_t i = 0; i < 3; i++)
		{
			if(i !=0)
			Servos_zhuaqu_preparation();
			while (1)
			{
				if (car_grab->data[1].data_x > (WIDE / 2) + CAR_GRAB_DATA_X_ERROR - CAR_GRAB_ERROR &&
					car_grab->data[1].data_x < (WIDE / 2) + CAR_GRAB_DATA_X_ERROR + CAR_GRAB_ERROR &&
					car_grab->data[1].data_y > (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR - CAR_GRAB_ERROR &&
					car_grab->data[1].data_y < (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR + CAR_GRAB_ERROR &&
					car_grab->Material_Color == car_grab->RGB[i])
				{
					break;
				}
				vTaskDelay(1);
			}
			Servos_zhuaqu(car_grab->Material_Color, grab_yuanliaoqu);
		}
	}
	else if (round == 2)
	{
		Servos_zhuaqu_preparation();
		car_adjust(&chassis, grab_yuanliaoqu, 1);
		for (uint8_t i = 3; i < 6; i++)
		{
			if(i !=3)
			Servos_zhuaqu_preparation();
			while (1)
			{
				if (car_grab->data[1].data_x > (WIDE / 2) + CAR_GRAB_DATA_X_ERROR - CAR_GRAB_ERROR &&
					car_grab->data[1].data_x < (WIDE / 2) + CAR_GRAB_DATA_X_ERROR + CAR_GRAB_ERROR &&
					car_grab->data[1].data_y > (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR - CAR_GRAB_ERROR &&
					car_grab->data[1].data_y < (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR + CAR_GRAB_ERROR &&
					car_grab->Material_Color == car_grab->RGB[i])
				{
					break;
				}
				vTaskDelay(1);
			}
			Servos_zhuaqu(car_grab->Material_Color, grab_yuanliaoqu);
		}
	}
}

/// @brief 车身位置校正
/// @param car_adjust "chassis_TypeDef"指针
/// @param location 车位置
void car_adjust(chassis_TypeDef *car_adjust, car_taskTypeDef location, uint8_t color)
{
	if (location == grab_yuanliaoqu)
	{
		while (1)
		{
			if (car_adjust->timeout_flag)
			{
				if (car_adjust->Time_out_stop_count == 0)
				{
					chassis_stop_now(car_adjust);
					car_adjust->Time_out_stop_count++;
				}
			}
			else
			{
				car_adjust->Time_out_stop_count = 0;
				if (car_adjust->Material_movement == DISABLE)
				{
					car_adjust->Car_adjust_stop_count = 0;
					chassis_vel_control(car_adjust, -PID_calc(&car_adjust->car_grab_adjust_x_pid, car_adjust->data[color].data_x, (WIDE / 2) + CAR_GRAB_DATA_X_ERROR),
										PID_calc(&car_adjust->car_grab_adjust_y_pid, car_adjust->data[color].data_y, (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR),
										0);
					if (car_adjust->data[color].data_x > (WIDE / 2) + CAR_GRAB_DATA_X_ERROR - CAR_GRAB_ADJUST_ERROR &&
						car_adjust->data[color].data_x < (WIDE / 2) + CAR_GRAB_DATA_X_ERROR + CAR_GRAB_ADJUST_ERROR &&
						car_adjust->data[color].data_y > (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR - CAR_GRAB_ADJUST_ERROR &&
						car_adjust->data[color].data_y < (HIGH / 2) + CAR_GRAB_DATA_Y_ERROR + CAR_GRAB_ADJUST_ERROR)
					{
						chassis_stop_now(car_adjust);
						break;
					}
				}
				else
				{
					if (car_adjust->Car_adjust_stop_count == 0)
					{
						chassis_stop_now(car_adjust);
						car_adjust->Car_adjust_stop_count++;
					}
				}
			}
			vTaskDelay(1);
		}
	}
	else if (location == put_processing || location == put_staging)
	{
		while (1)
		{
			// 未接收上位机消息
			if (car_adjust->timeout_flag)
			{
				if (car_adjust->Time_out_stop_count == 0)
				{
					chassis_stop_now(car_adjust);
					car_adjust->Time_out_stop_count++;
				}
			}
			else
			{
				car_adjust->Time_out_stop_count = 0;
				chassis_vel_control(car_adjust, -PID_calc(&car_adjust->car_put_adjust_pid, car_adjust->data[color].data_x, (WIDE / 2) + CAR_PUT_DATA_X_ERROR),
									PID_calc(&car_adjust->car_put_adjust_pid, car_adjust->data[color].data_y, (HIGH / 2) + CAR_PUT_DATA_Y_ERROR),
									0);
				if (car_adjust->data[color].data_x > (WIDE / 2) + CAR_PUT_DATA_X_ERROR - CAR_PUT_ADJUST_ERROR &&
					car_adjust->data[color].data_x < (WIDE / 2) + CAR_PUT_DATA_X_ERROR + CAR_PUT_ADJUST_ERROR &&
					car_adjust->data[color].data_y > (HIGH / 2) + CAR_PUT_DATA_Y_ERROR - CAR_PUT_ADJUST_ERROR &&
					car_adjust->data[color].data_y < (HIGH / 2) + CAR_PUT_DATA_Y_ERROR + CAR_PUT_ADJUST_ERROR)
				{
					chassis_stop_now(car_adjust);
					break;
				}
			}
			vTaskDelay(1);
		}
	}
}

/// @brief 物料放置
/// @param car_put "chassis_TypeDef"变量指针.
/// @param location 车位置
/// @param round 趟数
/// @param angle 放置前进行角度校正
void car_put(chassis_TypeDef *car_put, car_taskTypeDef location, uint8_t round, fp32 angle)
{
	angle = data_conversion(angle);
	car_put->car_now_x = 0;
	car_put->car_now_y = 0;
	car_put->pos_compensate = 0;
	Servos_zhuaqu_preparation();
	car_adjust(car_put, location, Green);//第一次车身校正
	if (location == put_processing)
	{
		if (round == 1)
		{
			for (uint8_t i = 0; i < 3; i++)
			{
				if (car_put->RGB[i] == Red)
				{
					car_move_a(0, -150 * 3200 / 248);
				}
				else if (car_put->RGB[i] == Green)
				{
					if (i != 0)
					{
						car_move_a(0, 0);
					}
				}
				else if (car_put->RGB[i] == Blue)
				{
					car_move_a(0, 150 * 3200 / 248);
				}
				car_turn(angle);
				car_adjust(car_put, location, car_put->RGB[i]);//第一次车身校正
				Servos_fangzhi(car_put->RGB[i]);
			}

			for (uint8_t i = 0; i < 3; i++)
			{
				Servos_zhuaqu_preparation();
				if (car_put->RGB[i] == Red)
				{
					car_move_a(0, -150 * 3200 / 248);
				}
				else if (car_put->RGB[i] == Green)
				{
					car_move_a(0, 0);
				}
				else if (car_put->RGB[i] == Blue)
				{
					car_move_a(0, 150 * 3200 / 248);
				}

				Servos_zhuaqu(car_put->RGB[i], location);

				if (i == 2 && car_put->RGB[i] == Red)
				{
					car_put->pos_compensate += 150 * 3200 / 248;
				}
				else if (i == 2 && car_put->RGB[i] == Blue)
				{
					car_put->pos_compensate -= 150 * 3200 / 248;
				}
			}
		}
		else if (round == 2)
		{
			for (uint8_t i = 3; i < 6; i++)
			{
				// Servos_zhuaqu_preparation();
				if (car_put->RGB[i] == 1)
				{
					car_move_a(0, -150 * 3200 / 248);
				}
				else if (car_put->RGB[i] == 2)
				{
					if (i != 3)
					{
						car_move_a(0, 0);
					}
				}
				else if (car_put->RGB[i] == 3)
				{
					car_move_a(0, 150 * 3200 / 248);
				}
				car_turn(angle);
				car_adjust(car_put, location, car_put->RGB[i]);//第一次车身校正
				Servos_fangzhi(car_put->RGB[i]);
			}

			for (uint8_t i = 3; i < 6; i++)
			{
				Servos_zhuaqu_preparation();
				if (car_put->RGB[i] == 1)
				{
					car_move_a(0, -150 * 3200 / 248);
				}
				else if (car_put->RGB[i] == 2)
				{
					car_move_a(0, 0);
				}
				else if (car_put->RGB[i] == 3)
				{
					car_move_a(0, 150 * 3200 / 248);
				}

				Servos_zhuaqu(car_put->RGB[i], location);

				if (i == 5 && car_put->RGB[i] == Red)
				{
					car_put->pos_compensate += 150 * 3200 / 248;
				}
				else if (i == 5 && car_put->RGB[i] == Blue)
				{
					car_put->pos_compensate -= 150 * 3200 / 248;
				}
			}
		}
	}
	else if (location == put_staging)
	{
		if (round == 1)
		{
			for (uint8_t i = 0; i < 3; i++)
			{
				// Servos_zhuaqu_preparation();
				if (car_put->RGB[i] == 1)
				{
					car_move_a(0, -150 * 3200 / 248);
				}
				else if (car_put->RGB[i] == 2)
				{
					if (i != 0)
					{
						car_move_a(0, 0);
					}
				}
				else if (car_put->RGB[i] == 3)
				{
					car_move_a(0, 150 * 3200 / 248);
				}
				car_turn(angle);
				car_adjust(car_put, location, car_put->RGB[i]);//第一次车身校正
				Servos_fangzhi(car_put->RGB[i]);

				if (i == 2 && car_put->RGB[i] == Red)
				{
					car_put->pos_compensate += 150 * 3200 / 248;
				}
				else if (i == 2 && car_put->RGB[i] == Blue)
				{
					car_put->pos_compensate -= 150 * 3200 / 248;
				}
			}
		}
		else if (round == 2)
		{
			for (uint8_t i = 3; i < 6; i++)
			{
				// Servos_zhuaqu_preparation();
				if (car_put->RGB[i] == 1)
				{
					car_move_a(0, -150 * 3200 / 248);
				}
				else if (car_put->RGB[i] == 2)
				{
					if (i != 3)
					{
						car_move_a(0, 0);
					}
				}
				else if (car_put->RGB[i] == 3)
				{
					car_move_a(0, 150 * 3200 / 248);
				}
				car_turn(angle);
				car_adjust(car_put, location, car_put->RGB[i]);//第一次车身校正
				Servos_fangzhi_a(car_put->RGB[i]);

				if (i == 5 && car_put->RGB[i] == Red)
				{
					car_put->pos_compensate += 150 * 3200 / 248;
				}
				else if (i == 5 && car_put->RGB[i] == Blue)
				{
					car_put->pos_compensate -= 150 * 3200 / 248;
				}
			}
		}
	}
}

/// @brief -90-1*0.3725
/// @param data 
/// @return 
fp32 data_conversion(fp32 data) {
	// if (data <= 0)
	// 	return data - ABS(data/90.0f) * 0.3725f;
	// else
	// 	return data + ABS(data/90.0f) * 0.3725f;
	return data;
}

void led(bool led) {
	if (led)
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 20000);
	else
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
}
