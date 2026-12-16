#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H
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

#include "main.h"
#include "c_data_typedef.h"
#include "can_user.h"
#include "pid.h"
#include "dt7_remote_read.h"
#include "crg_filter.h"
#include "usb_task.h"
#include "referee.h"
#define CHASSIS_LOOP_TIME 2                        // 预留的底盘任务周期配置（节拍）
#define MINI_CHASSIS_INIT_TIME 100                 // 任务初始化前后各等待的节拍数


#define MAX_CURRENT_3508 16384       // 3508 电流指令原始值的上限
#define RAD_TO_ANGLE 57.2957795f     // 弧度转换为角度的系数

/*REMOTE_DT7*/
#define CHASSIS_REMOTE_DEADLINE 10   // 遥控器摇杆死区阈值（预留）
#define CHASSIS_VX   3               // 纵向摇杆通道下标（预留）
#define CHASSIS_VY   2               // 横向摇杆通道下标（预留）
#define CHASSIS_WZ   1               // 旋转摇杆通道下标（预留）
#define LEFT         1               // 左拨杆下标配置（预留）
#define RIGHT        0               // 右拨杆下标配置（预留）
#define ACTION_FLAG  80              // 摇杆触发动作的阈值（预留）
#define RC_X_SENSE   8              // 纵向遥控量到速度给定的倍率
#define RC_Y_SENSE   8              // 横向遥控量到速度给定的倍率


/* 底盘键盘控制位 */
#define FORWARED        ((uint8_t)1<<0)  // 纵向按键数据的前进位
#define BACK            ((uint8_t)1<<1)  // 纵向按键数据的后退位
#define RGHTWARD        ((uint8_t)1<<0)  // 横向按键数据的右移位
#define LEFTWARD        ((uint8_t)1<<1)  // 横向按键数据的左移位

#define CAP_ON_KEY       KEY_PRESSED_OFFSET_SHIFT  // 超电模式的 Shift 键掩码（预留）
#define TOP_ON_KEY       KEY_PRESSED_OFFSET_C  // 小陀螺模式的 C 键掩码（预留）

/*麦轮正向解算*/
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VX 0.25f        // 轮速到纵向反馈的换算系数
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VY 0.25f        // 轮速到横向反馈的换算系数
#define MOTOR_SPEED_TO_CHASSIS_SPEED_WZ 0.25f        // 轮速到旋转反馈的换算系数，之后再除以力臂
#define MOTOR_DISTANCE_TO_CENTER        0.364f        // 麦轮解算用的等效旋转力臂
//底盘跟随角度
#define CHASSIS_FOLLOW_GIMBAL_ANGLE_NOMAL 0.0f       // 普通跟随的目标相对角（rad，预留）
#define CHASSIS_FOLLOW_GIMBAL_ANGLE_CHANGE 0.0f      // 掉头跟随的目标相对角（rad，预留）

/*chassis speed_pid*/
#define CHASSIS_SPEED_PID_P 25.0f  // 轮速环比例系数
#define CHASSIS_SPEED_PID_I 0.15f                   // 轮速环积分系数的初始值
#define CHASSIS_SPEED_PID_D 10.0f  // 轮速环微分系数
#define CHASSIS_SPEED_PID_MAX_OUT MAX_CURRENT_3508  // 轮速环输出电流指令的限幅
#define CHASSIS_SPEED_PID_MAX_I_OUT 10000.0f         // 轮速环积分限幅参数的初始值
#define CHASSIS_SPEED_PID_MAX_P_OUT  5000.0f
/*chassis follow_gimbal_pid*/
#define CHASSIS_FOLLOW_GIMBAL_PID_P 50000.0f  // 云台跟随角度环比例系数
#define CHASSIS_FOLLOW_GIMBAL_PID_I 300.0f  // 云台跟随角度环积分系数
#define CHASSIS_FOLLOW_GIMBAL_PID_D 0.0f  // 云台跟随角度环微分系数
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT 10000.0f  // 云台跟随角度环输出限幅
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_I_OUT 4000.0f  // 云台跟随角度环积分限幅

#define CHASSIS_SOLLOW_GIMBAL_FORWARD_KP  0.00f  // 陀螺仪 Z 轴角速度到轮速补偿量的系数

/*chassis_power_buffer_control*/
#define BUFFER_PID_P            -2.5f  // 缓冲能量控制的比例系数
#define BUFFER_PID_I            -0.001f  // 缓冲能量控制的积分系数
#define BUFFER_PID_D            -0.000f  // 缓冲能量控制的微分系数
#define BUFFER_PID_MAX_OUT      60  // 缓冲能量控制输出的功率修正限幅（W）
#define BUFFER_PID_MAX_I_OUT    10  // 缓冲能量控制的积分限幅（W）
//dt7控制下的底盘速度 VX_VY
#define CHASSIS_SPEED_MAX_VX_DT7 3300.0f        // 遥控模式纵向速度上限（预留）
#define CHASSIS_SPEED_MAX_VY_DT7 3300.0f  // 遥控模式横向速度上限（预留）
//比赛键盘控制下的底盘速度 VX_VY
#define CHASSIS_SPEED_MAX_VX_KEYBOARD 8000.0f   // 键盘模式纵向速度上限（预留）
#define CHASSIS_SPEED_MAX_VY_KEYBOARD 6000.0f  // 键盘模式横移时的给定幅值
//超电下小陀螺 WZ 
#define CHASSIS_SPEED_TOP_CAP_ON  26000.0f       // 开启超电模式时的小陀螺旋转给定幅值
#define CHASSIS_SPEED_TOP_CAP_OFF 26000.0f  // 关闭超电模式时的小陀螺旋转给定幅值

//底盘功率测试开关（台架调试用）
//CHASSIS_POWER_TEST_ON=1：忽略裁判系统功率上限、超电和缓冲能量计算，强制使用 CHASSIS_POWER_TEST_LIMIT_W
//测试完成后请改回 0；比赛时必须为 0
#define CHASSIS_POWER_TEST_ON 0
#define CHASSIS_POWER_TEST_LIMIT_W 55.0f
//功率拟合
#define K0 0.6641993412640775f  // 电机功率模型的常数项
#define K1 0.006444284468539646f  // 电机功率模型的电流一次项系数
#define K2 0.0001423857226262331f  // 电机功率模型的角速度一次项系数
#define K3 0.017644430204543864f  // 电机功率模型的电流与角速度乘积项系数
#define K4 0.1650143850678085f  // 电机功率模型的电流平方项系数
#define K5 3.096721772539512e-05f  // 电机功率模型的角速度平方项系数
//功率控制
#define CHASSIS_POWER_BUFFER_USE_MAX_NO_GAIN 40;  // 无增益档的缓冲能量使用基准（J）
#define CHASSIS_POWER_BUFFER_USE_MAX_GAIN   200;  // 有增益档的缓冲能量使用基准（J）
#define CHASSIS_POWER_BUFFER_ALl_NO_GAIN     60;  // 无增益档的缓冲能量上限配置（J）
#define CHASSIS_POWER_BUFFER_ALL_GAIN       250;  // 有增益档的缓冲能量上限配置（J）
#define CHASSIS_POWER_RM_KP                 0.5;  // 缓冲能量恢复比例系数（预留）
//功率分配
#define CHASSIS_POWER_TO_ACTION_GAIN        1.0f;  // 动作功率缩放系数（预留）
#define CHASSIS_POWER_VX_GAIN               0.4f;  // 纵向动作的功率分配权重（预留）
#define CHASSIS_POWER_VY_GAIN               0.3f;  // 横向动作的功率分配权重（预留）
#define CHASSIS_POWER_WZ_GAIN               0.3f;  // 旋转动作的功率分配权重（预留）

#define RPM_RADS                            0.1047197533333   // 电机转速从转/分换算为 rad/s 的系数
#define MA_A                                0.0012207031250   // 3508 电流原始值换算为 A 的系数

#define LPF_CHASSIS_X                        0.08f  // 纵向指令低通时间常数（s，仅初始化）
#define LPF_CHASSIS_Y                        0.08f  // 横向指令低通时间常数（s，仅初始化）
#define LPF_CHASSIS_Z                        0.02f  // 旋转指令低通时间常数（s）

#define SLOPE_CHASSIS_X_ACCL                 1000.5f  // 纵向给定每次加速的步长
#define SLOPE_CHASSIS_X_RETA                 1000.5f  // 纵向给定每次减速的步长
#define SLOPE_CHASSIS_Y_ACCL                 1000.5f  // 横向给定每次加速的步长
#define SLOPE_CHASSIS_Y_RETA                 1000.5f  // 横向给定每次减速的步长
#define SLOPE_CHASSIS_W_ACCL                 5.5f  // 旋转给定每次加速的步长（预留）
#define SLOPE_CHASSIS_W_RETA                 1.5f  // 旋转给定每次减速的步长（预留）

#define HALF_ECD_RANGE        32768  // 偏航编码器半圈计数，用于判断角差回绕
#define ECD_RANGE             65536  // 偏航编码器一整圈的计数
#define YAW_CHANGE_WAIT_TIME    1600          // 掉头等待的计数参数（判断时取一半）
#define YAW_ZERO_ANGLE_SET      57300         // 普通跟随的偏航编码器零点
#define YAW_CHANGE_ANGLE_SET    27300         // 掉头跟随的偏航编码器零点
#define MOTOR_ECD_TO_RAD       0.0000958738f  // 偏航编码器每个计数对应的角度（rad）


/* 底盘控制模式 */
typedef enum
{
    CHASSIS_ZERO_FORCE,      // 零力模式，发送零电流
    CHASSIS_NO_MOVE,         // 静止模式，底盘速度给定清零
    CHASSIS_NO_FOLLOW_GIMBAL,//不跟随云台模式
    CHASSIS_FOLLOW_GIMBAL,   //跟随云台模式
} chassi_mode_e;


typedef enum
{
    CAP_OFF,  // 关闭超电模式
    CAP_ON,  // 请求开启超电模式
} cap_mode_e;

typedef enum
{
	TOP_OFF,  // 关闭小陀螺模式
	TOP_ON,  // 开启小陀螺模式
} top_mode_e;

typedef enum
{
    CHASSIS_FOLLOW_GIMABL_NOMAL,  //普通跟随方向
    CHASSIS_FOLLOW_GIMABL_CHANGE,  // 掉头后的跟随方向
}chassis_follow_gimbal_state_e;

typedef enum
{
    CHASSIS_TOP_INVE,            // 小陀螺使用正的旋转给定
    CHASSIS_TOP_FWAD,  // 小陀螺使用负的旋转给定
}chassis_top_direction_e;

typedef struct
{
	const motor_measure_t *chassis_motor_feedback;  // 该轮电机的反馈数据指针
    fp32 speed_rpm;  // 电机反馈转速（转/分）
    fp32 speed_set;  // 轮速解算给出的电机目标转速（转/分）
    fp32 accel;  // 电机加速度（预留）
    int16_t give_current;       // 发送给电机的电流指令原始值
    fp32 motor_power;           // 用反馈电流和转速估算的功率（W）
	fp32 motor_use_power;       // 用电流指令和反馈转速估算的需求功率（W）
	fp32 motor_i;				// 电机反馈电流（A）
	fp32 motor_use_i;           // 轮速环给出的电流需求（A）
	fp32 motor_w;               // 电机反馈角速度（rad/s）
	fp32 motor_p;               // 限功率时分配给该轮的功率（W）
}chassis_motor_t;

typedef struct
{
	chassis_follow_gimbal_state_e gimbal_change;  // 当前跟随方向，用于选择偏航零点
	chassis_follow_gimbal_state_e gimbal_change_last;  // 上一次跟随方向，用于判断掉头切换
	uint8_t  gimbal_change_flag;  // 一键掉头标志（预留）
	uint32_t gimbal_change_time;  // 一键掉头计时（预留）
	uint32_t gimbal_change_chassis_time;  // 掉头期间暂停旋转的循环计数
	uint8_t  gimbal_change_chassis_flag;  // 底盘是否处于掉头等待阶段
}chassis_follow_change_t;


typedef struct
{
    const super_cap_t *super_cap;  // 超级电容电压反馈
    const RM_Referee_system_t *chassis_rm_data;  // 裁判系统数据，用于读取功率上限和缓冲能量
    const RC_ctrl_t *chassis_dt7_remote_control;  // 本机遥控器解码数据（预留）
	const chassis_c_get_data_t *chassis_gimbal_can_data;  // 云台转发的遥控、键盘和模式数据
    chassis_motor_t chassis_motor[4];  // 四个麦轮电机的反馈和控制量
	const motor_measure_t *gimbal_yaw_motor;  // 云台偏航编码器反馈
	const fp32 *chassis_ins_point;  // 本机陀螺仪三轴数据
	
	chassis_follow_change_t chassis_follow;  // 跟随方向和掉头等待状态
	
	slope_plan_t chassis_vx;  // 纵向给定的斜坡规划状态
	slope_plan_t chassis_vy;  // 横向给定的斜坡规划状态
	slope_plan_t chassis_w;  // 旋转给定的斜坡规划状态（仅初始化）
	
    pid_type_def chassis_speed_pid[4];  // 四个电机各自的轮速环
    pid_type_def chassis_follow_gimbal_pid;  // 由相对角误差生成旋转给定的角度环
	pid_type_def rm_buffer_control_pid;  // 按缓冲能量修正可用功率的控制器

    chassi_mode_e chassis_mode;  // 当前底盘控制模式
    chassi_mode_e chassis_mode_last;  // 上一次记录的底盘模式
    cap_mode_e chassis_cap_mode;  // 当前超电模式
    top_mode_e chassis_top_mode;  // 当前小陀螺模式
    chassis_follow_gimbal_state_e chassis_follow_gimbal_state;  // 跟随方向字段（预留）
    chassis_top_direction_e chassis_top_direction;  // 小陀螺旋转给定的方向
    
    lpf_t chassis_cmd_vx_lpf;  // 纵向给定的低通滤波状态（仅初始化）
    lpf_t chassis_cmd_vy_lpf;  // 横向给定的低通滤波状态（仅初始化）
    lpf_t chassis_cmd_wz_lpf;  // 旋转给定的低通滤波状态

    fp32 vx_now;                      // 由四轮转速反算的纵向反馈（按轮速标度）
	fp32 vy_now;                      // 由四轮转速反算的横向反馈（按轮速标度）
	fp32 wz_now;                      // 由四轮转速和力臂反算的旋转反馈
	fp32 vx_set;                      // 纵向速度给定（按轮速标度）
	fp32 vy_set;                      // 横向速度给定（按轮速标度）
	fp32 wz_set;                      // 旋转给定，乘力臂后参与轮速分配
	fp32 relative_angle;              // 由偏航编码器算出的云台与底盘相对角（rad）
	fp32 set_relative_angle;          // 角度环要跟踪的目标相对角（rad）

    fp32 vx_nomal_speed;  // 遥控或键盘给出的纵向基础速度
    fp32 vy_nomal_speed;  // 遥控或键盘给出的横向基础速度
    fp32 wz_nomal_speed;  // 由跟随角度环或小陀螺模式给出的基础旋转量

    fp32 vx_max_speed;  // 随裁判系统功率上限和超电模式变化的键盘纵向限速
    fp32 vy_max_speed;  // 横向速度上限（预留）
    fp32 wz_max_speed;  // 旋转给定上限（预留）

	fp32 vx_add_speed;  //x方向速度增量 
	fp32 vy_add_speed;  //y方向速度增量 
	fp32 wz_add_speed;  //z旋转速度增量

    fp32 chassis_power;          // 按四个电机的反馈估算的总功率（W）
	fp32 chassis_power_use;      // 按四个电机的电流指令估算的总需求功率（W）
    fp32 chassis_buffer_rm;      // 按裁判系统数据选取的缓冲能量上限（J）
    fp32 chassis_buffer_user;    // 按裁判系统数据选出的缓冲能量使用基准（J）
    fp32 chassis_power_max;      // 规则功率上限字段（W，预留）
    fp32 chassis_power_user_can; // 可用功率字段（W，预留）

    fp32 chassis_action_vx_error;  // 纵向动作误差（预留）
    fp32 chassis_action_vy_error;  // 横向动作误差（预留）
    fp32 chassis_action_wz_error;  // 旋转动作误差（预留）
    fp32 chassis_action_vx_gain;  // 纵向功率分配比例（预留）
    fp32 chassis_action_vy_gain;  // 横向功率分配比例（预留）
    fp32 chassis_action_wz_gain;  // 旋转功率分配比例（预留）
	
	int16_t gimbal_change_chassis_time;  // 掉头计时字段（预留）
	
	fp32 chassis_x_slope_accl;  // 纵向斜坡加速步长
	fp32 chassis_x_slope_rate;  // 纵向斜坡减速步长
	fp32 chassis_y_slope_accl;  // 横向斜坡加速步长
	fp32 chassis_y_slope_rate;  // 横向斜坡减速步长
	fp32 chassis_w_slope_accl;  // 旋转斜坡加速步长（仅初始化）
	fp32 chassis_w_slope_rate;  // 旋转斜坡减速步长（仅初始化）
	
	fp32 chassis_gyro;  // 陀螺仪 Z 轴角速度（rad/s），用于轮速补偿
} chassis_control_t;

extern void Chassis_Task(void const * argument);
#endif
