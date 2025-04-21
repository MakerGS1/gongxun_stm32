#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "main.h"
#include "pid.h"

#define LF_WHEEL    1-1   //左前
#define RF_WHEEL    2-1   //右前
#define LR_WHEEL    3-1   //左后
#define RR_WHEEL    4-1   //右后
#define CAR_SPEED   120
#define CAR_ACC     150

/*转向宏*/
#define CAR_TURN_PID_KP         0.1f    
#define CAR_TURN_PID_KI         0.0f
#define CAR_TURN_PID_KD         0.0f 
#define CAR_TURN_PID_MAX_OUT    2.0f 
#define CAR_TURN_PID_MAX_IOUT   0.0f 

#define CAR_TURN_ANGLE_ERROR    0.2f    //转向角误差精度

/*物料放置宏*/
#define CAR_PUT_ADJUST_PID_KP           0.001f    
#define CAR_PUT_ADJUST_PID_KI           0.0f
#define CAR_PUT_ADJUST_PID_KD           0.0f 
#define CAR_PUT_ADJUST_PID_MAX_OUT      0.05f 
#define CAR_PUT_ADJUST_PID_MAX_IOUT     0.0f 

#define CAR_PUT_ADJUST_ERROR   5		
#define CAR_PUT_DATA_X_ERROR   -7
#define CAR_PUT_DATA_Y_ERROR   20

/*物料抓取宏*/
#define CAR_GRAB_ADJUST_X_PID_KP          0.001f    
#define CAR_GRAB_ADJUST_X_PID_KI          0.0f
#define CAR_GRAB_ADJUST_X_PID_KD          0.0f 
#define CAR_GRAB_ADJUST_X_PID_MAX_OUT     0.03f 
#define CAR_GRAB_ADJUST_X_PID_MAX_IOUT    0.0f 

#define CAR_GRAB_ADJUST_Y_PID_KP          0.001f    
#define CAR_GRAB_ADJUST_Y_PID_KI          0.0f
#define CAR_GRAB_ADJUST_Y_PID_KD          0.0f 
#define CAR_GRAB_ADJUST_Y_PID_MAX_OUT     0.03f 
#define CAR_GRAB_ADJUST_Y_PID_MAX_IOUT    0.0f 

#define CAR_GRAB_ADJUST_ERROR   5		
#define CAR_GRAB_DATA_X_ERROR   -2  
#define CAR_GRAB_DATA_Y_ERROR   35 

#define CAR_GRAB_ERROR   80		


/*直线pid参数*/
#define CAR_LINE_PID_KP          0.035f    
#define CAR_LINE_PID_KI          0.001f
#define CAR_LINE_PID_KD          0.0f 
#define CAR_LINE_PID_MAX_OUT     0.5f 
#define CAR_LINE_PID_MAX_IOUT    0.01f 

/*位置pid参数*/
#define CAR_POS_PID_KP          0.003f    
#define CAR_POS_PID_KI          0.0f
#define CAR_POS_PID_KD          0.0f 
#define CAR_POS_PID_MAX_OUT     0.5f 
#define CAR_POS_PID_MAX_IOUT    0.0f 

//分辨率
#define WIDE    640 
#define HIGH    480 

// 抖动阈值（单位：假设为坐标单位）
#define MOVEMENT_THRESHOLD 3  // 如果物料的坐标变化小于该阈值，则认为物料静止

#define RAD_TO_RPM (60.0f / (2.0f * 3.140f * 0.0350f))  // rad/s 转换为 RPM 的系数

#define CAR_POS_ERROR       10      //位置pid误差

typedef enum
{
    STOP,
    RUN,
}car_statusTypeDef;

typedef enum
{
	car_NULL,
    scan_the_QR_code,   //二维码
    grab_yuanliaoqu,   	//原料区抓取
    put_processing,    	//放置加工区
	put_staging,		//放置暂存区
    maduo,
}car_taskTypeDef;

typedef enum
{
    null,
    Red,
    Green,
    Blue,
}Material_ColorTypeDef;

typedef struct 
{
    // uint16_t red_data_x, red_data_y,
    //     green_data_x, green_data_y,
    //     blue_data_x, blue_data_y;

    // int16_t
    //     red_prev_x,red_prev_y,
    //     green_prev_x, green_prev_y,
    //     blue_prev_x, blue_prev_y,

    //     red_current_x, red_current_y,
    //     green_current_x, green_current_y,
    //     blue_current_x, blue_current_y;
    // int16_t red_dx, red_dy,
    //     green_dx, green_dy,
    //     blue_dx, blue_dy;

    uint16_t data_x, data_y;
    int16_t prev_x,prev_y,
        current_x, current_y,
        dx, dy;

}data_t;


typedef struct
{
    car_taskTypeDef car_task;
    Material_ColorTypeDef Material_Color;       //物料颜色
    car_statusTypeDef car_status;               //车状态
    pid_type_def car_turn_pid;
    pid_type_def car_put_adjust_pid;
    pid_type_def car_grab_adjust_x_pid;           
    pid_type_def car_grab_adjust_y_pid;           
    pid_type_def car_line_pid;                  //直线pid
    pid_type_def car_pos_pid;                   //位置pid

    fp32 car_pos_pid_max_out;

    fp32 yaw;                                   //当前角度
    fp32 accumulated_angle ;                    // 累计角度
    fp32 previous_angle ;                       //上一次读取的角度
    fp32 target_angle;
    FunctionalState Material_movement;			//物料运动

    int32_t car_now_x;
    int32_t car_now_y;

    int32_t pos_compensate;     //距离补偿

    uint32_t sys_tick_count, time_count;  
    uint8_t timeout_flag ; 
    uint8_t data_received_flag ; 
    uint8_t Time_out_stop_count, Car_adjust_stop_count;

    uint8_t RGB[6];

    data_t data[4];

    bool start;

    char str[100]; //串口屏命令

}chassis_TypeDef;
extern chassis_TypeDef chassis;

void car_move(int32_t x, int32_t y);
void car_move_a(int32_t x, int32_t y);
void car_move_set(int32_t x, int32_t y);
void car_move_set_a(int32_t x, int32_t y);
void car_turn(fp32 angle);
void car_grab(chassis_TypeDef *car_grab, uint8_t round);
void car_adjust(chassis_TypeDef *car_adjust, car_taskTypeDef location, uint8_t color);
void car_put(chassis_TypeDef *car_put, car_taskTypeDef location, uint8_t round, fp32 angle);
void car_zhixing_guaiwan_zhixing(fp32 guaiwan_angle, fp32 first_pos, fp32 second_pos, fp32 first_vel, fp32 second_vel, bool xuanzhuan_flag, fp32 last_angle);//直行、拐弯、直行连续
void car_x_pos(fp32 pos, fp32 vel, bool xuanzhuan_flag, fp32 last_angle);//直行、拐弯、直行连续
void car_y_pos(fp32 pos, fp32 vel, bool xuanzhuan_flag, fp32 last_angle);//直行、拐弯、直行连续
fp32 data_conversion(fp32 date);
void led(bool led);

#endif
