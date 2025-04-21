#include "go_m8010_motor.h"
#include "cmsis_os.h"
#include "stdio.h"
#include "arm_math.h"

MotorCmd_t cmd = {0};
MotorData_t data = {0};

HAL_StatusTypeDef tx_res;
HAL_StatusTypeDef rx_res;

go_m8010_motor_t go_m8010_motor;

//====== 可配置参数 ======//
#define POS_STEP       0.1f    	// 单步位置变化量
#define STEP_INTERVAL  2     	// 步进间隔(ms)
#define ACCEPT_ERROR   0.01f    // 位置达成判定阈值
//========================//

#define GO_M8010_MOTOR_POS_ERROR	0.2f

// 控制变量
float go_m8010_motor_target_pos = 3.14f;    // 最终目标位置
static float current_cmd = 0.0f;   // 当前指令位置
static uint32_t step_timer = 0;    // 步进计时器
static uint8_t motion_state = 0;   // 0=停止 1=正方向运动 2=负方向运动


void go_m8010_motor_init(void) {

}
/// @brief go_m8010_motor电机角度设置
/// @param target_pos 
void go_m8010_motor_set(fp32 target_pos) {
	current_cmd = data.Pos;
	cmd.id = 0;
	cmd.mode = 1;
	cmd.K_P = 0.6;
	cmd.K_W = 0.03;
	cmd.Pos = data.Pos;
	cmd.W = 0;
	cmd.T = 0;
	while (1)
	{
		step_timer++;
		// 到达判定
		if(fabs(current_cmd - target_pos) <= ACCEPT_ERROR) {
		  motion_state = 0; // 停止运动
		}
		else {
		  // 确定运动方向
		  motion_state = (target_pos > current_cmd) ? 1 : 2;
		}
		// 步进式位置更新
		if(motion_state != 0 && step_timer >= STEP_INTERVAL) {
		  if(motion_state == 1) {
			current_cmd = current_cmd + POS_STEP;
		  } else {
			current_cmd = current_cmd - POS_STEP;
		  }
		  cmd.Pos = current_cmd;
		  step_timer = 0;
		}
		
		if (fabs(data.Pos - target_pos) <= GO_M8010_MOTOR_POS_ERROR) {
			break;
		}
		vTaskDelay(1);
	}
}

void RS485_Task(void *argument) {
	RS485_Task_init();
	vTaskDelay(100);
	while (1)
	{
//		go_m8010_motor_control(&cmd);
//		go_m8010_motor_data_receive(&data);
		vTaskDelay(10);
	}
}

void RS485_Task_init(void) {

}

void go_m8010_motor_control(MotorCmd_t *cmd) {
    modify_data(cmd);

    RS485_TxMode();
    tx_res = HAL_UART_Transmit(&huart6, (uint8_t *)&cmd->motor_send_data, sizeof(cmd->motor_send_data), 1);
}

void go_m8010_motor_data_receive(MotorData_t *data) {

    RS485_RxMode();
    rx_res = HAL_UART_Receive(&huart6, (uint8_t *)&data->motor_recv_data, sizeof(data->motor_recv_data), 10);
    if (rx_res == HAL_TIMEOUT)
    {
      data->timeout++;	  
    }
    extract_data(data);
    if (data->MError != 0)
    {
      /* 电机MError不等于0 代表电机进入了错误状态 此时电机进入阻尼模式 且不会响应任何运动控制指令 */
      /* 你的机器人系统需要为此 Do something ... 例如: 控制其他电机进入阻尼状态 防止继续运动 */
    }
}
