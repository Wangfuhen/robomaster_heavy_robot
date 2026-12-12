#ifndef CAN_USER_H
#define CAN_USER_H
/*
                                                                                                                                                                    
                                                                                                                                                                                   
                         ||                  |||                                                                                              |||                   |||||||||      
                         ||           ||||||||||||||       ||||||||||||||||||        |||||||                             ||||||||      ||||||||||||||            |||||||||||||||   
                        ||||           ||||||||||||||       |||||||||||||||||      ||||||||||                          ||||||||||||     ||||||||||||||          |||||      |||||   
                        ||||             ||||   ||||||        ||||        |||     ||||   ||||                         |||||    ||||       ||||   ||||||        ||||          |||   
                        ||||             ||||    |||||        ||||         ||     |||      ||                        ||||        |||      ||||    |||||       ||||            ||   
                       ||||||            ||||     ||||        ||||         ||    ||||      ||                       ||||         |||      ||||     ||||      ||||             ||   
                       || |||            ||||     ||||        ||||               ||||      ||                      ||||           ||      ||||     ||||      ||||                  
                      ||| |||            ||||     ||||        ||||       ||       ||||                             ||||                   ||||     ||||     |||||                  
                      ||  ||||           ||||    ||||         ||||       ||       ||||||                           ||||                   ||||    ||||      ||||                   
                      ||   |||           ||||   ||||          ||||       ||        |||||||                        ||||                    ||||   ||||       ||||                   
                     |||   ||||          ||||||||||           |||||||||||||         ||||||||                      ||||                    ||||||||||        ||||                   
                     ||||||||||          ||||  ||||           |||||||||||||           |||||||                     ||||                    ||||  ||||        ||||        |||||||||||
                    |||||||||||          ||||   ||||          ||||       ||             ||||||                    ||||                    ||||   ||||       ||||        |||||||||||
                    |||     ||||         ||||   ||||          ||||       ||               ||||                    ||||                    ||||   ||||       |||||           ||||   
                    ||      ||||         ||||    ||||         ||||       ||      ||        |||                    ||||                    ||||    ||||       ||||           ||||   
                   |||       |||         ||||    |||||        ||||        |  ||  |||       |||                     ||||                   ||||    |||||      |||||          ||||   
                   ||        ||||        ||||     ||||        ||||          |||  |||       |||                     ||||           ||      ||||     ||||      |||||          ||||   
                   ||         |||        ||||     |||||       ||||          |||  ||||      |||                      ||||          ||      ||||     |||||      |||||         ||||   
                  |||         ||||       |||||     ||||||     ||||         |||   ||||||  ||||                       ||||         |||      |||||     ||||||     ||||||      |||||   
               |||||||||   |||||||||  ||||||||||   ||||||| |||||||||||||||||||    ||||||||||                         |||||     ||||    ||||||||||   |||||||      ||||||||||||||      
               |||||||||   |||||||||  ||||||||||    |||||| |||||||||||||||||||      ||||||                             ||||||||||||    ||||||||||    ||||||        |||||||||       
                                                                                                                         ||||||||                                                  
                                                                                                                                                                                   
                                                                                                ||||||||||||||||                                                                   
                                                                                                ||||||||||||||||                                                                                                                                                                   
 
*/
#include "c_data_typedef.h"
#include "can_init.h"
#include "referee.h"
#include <stdbool.h>
#define gimbal_can hcan2  // 云台通信使用的总线句柄
#define chassis_can hcan1  // 底盘电机和超电使用的总线句柄

typedef enum
{
    /*chassis_motor_get*/ 
    /****    hcan1  底盘电机  ****/   
    CAN1_3508_M1_ID = 0x201,   // 底盘 1 号电机的反馈帧
    CAN1_3508_M2_ID = 0x202,  // 底盘 2 号电机的反馈帧
    CAN1_3508_M3_ID = 0x203,  // 底盘 3 号电机的反馈帧
    CAN1_3508_M4_ID = 0x204,  // 底盘 4 号电机的反馈帧

    /* hcan2 云台偏航电机 */
    CAN2_yaw_motor_id=0x141,           // 预留的偏航电机报文标识，当前从云台转发帧读取编码器

    /*chassis_motor_send_flag_id*/
    CAN1_chassis_flag_id   =  0x200,   // 四个底盘电机共用的电流指令帧
	
    /*other_msg_id*/
	CAN2_send_gimbal_msg   =  0x308,    // 底盘发给云台的裁判系统数据帧
	CAN2_recive_gimbal_msg =  0x307,    // 底盘接收云台遥控、键盘和模式数据的帧
	CAN2_send_gimbal_pitch =0X306,      // 底盘发给云台的俯仰角数据帧
	
	CAN1_recive_cap_msg = 0X304,        // 底盘接收的超电反馈帧
	CAN1_send_cap_msg   = 0X305,        // 底盘发给超电的功率上限和缓冲能量数据帧
	
}can_msg_id;


typedef struct 
{
    uint16_t ecd;           // 电机编码器读数
    int16_t speed_rpm;      // 电机反馈转速（转/分）
    int16_t given_current;  // 反馈帧中的转矩电流原始值
    uint8_t temperate;      //转子温度
    int16_t last_ecd;       //上一次编码器值
    int16_t delta_ecd;      // 编码器计数增量（预留）
    int16_t round;          // 编码器累计圈数（预留）
}motor_measure_t;

typedef struct can_user
{
	fp32 V_cap_value;                         // 超级电容电压（V）
}super_cap_t;

typedef struct 
{
	int16_t x_rc_data;        // 云台转发的纵向摇杆量（有符号 16 位）
	int16_t y_rc_data;        // 云台转发的横向摇杆量（有符号 16 位）
	uint8_t x_key_data;       // 纵向键盘方向位，表示前进和后退
	uint8_t y_key_data;       // 横向键盘方向位，表示右移和左移
	uint8_t chassis_mode;     // 底盘模式编号（2 位）
	uint8_t cap_mode;         // 超电模式指令（1 位）
	uint8_t top_mode;         // 小陀螺模式指令（1 位）
	uint8_t follow_mode;      // 云台发来的当前掉头状态（1 位）
	uint8_t follow_mode_last; // 云台发来的上一次掉头状态（1 位）
	uint8_t key_control;      // 输入来源选择，1 为键盘，其余为遥控
	
}chassis_c_get_data_t;

/*CAN_send*/
extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);  //chassis
extern void CAN_cmd_cap(RM_Referee_system_t *rm_data);                                        //chassis_to_cap
extern void CAN_chassis_send_gimbal(RM_Referee_system_t *rm_data);                            //
extern void CAN_chassis_ramp_pitch_to_gimbal(fp32 pitch);
extern void CAN_cmd_chassis_read(uint8_t id,int16_t current);
/*CAN_recive_point*/
extern const motor_measure_t *get_motor_chassis_motor_measure_point(uint8_t i);
extern const motor_measure_t *get_motor_gimbal_yaw_measure_point(void);
extern const super_cap_t *get_super_cap_measure_point(void);
extern const chassis_c_get_data_t *get_c_gimbal_data_point(void);


#endif

