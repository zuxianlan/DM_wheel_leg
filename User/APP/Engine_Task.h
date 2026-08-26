/**
******************************************************************************
  * @file           : ChassisR_Task.c
  * @author         : zhuhechen
  * @brief          : 基于 gagami 代码修改的底盘主控任务
  * @attention      : None
  * @date           : 2026/7/26
  ******************************************************************************
  */
#ifndef MY_WHEEL_LEG_ENGINE_TASK_H
#define MY_WHEEL_LEG_ENGINE_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "filter.h"
#include "fsm.h"
#include "INS_Task.h"
#include "motor_dm.h"
#include "PID_Control.h"
#include "remote_control.h"
#include "slope.h"

/* Define --------------------------------------------------------------------*/
#define CHASSIS_DT  0.001f  // 底盘控制周期 1 ms
// 遥控器参数
#define RC_to_Chassis_Yaw_Gain -0.001f
#define RC_to_Chassis_Leg_Gain 0.0005f
#define DR16_Rocker_Dead_Zone 0.03f
// 最大速度
#define MAX_Velocity 1.0f
// 最小腿长
#define MIN_LEG_LENGTH 0.07f
// 最大腿长
#define MAX_LEG_LENGTH 0.2f
// 每条腿分担的重力
#define LEG_MG 20.0f
/* Enum ----------------------------------------------------------------------*/
typedef enum
{
  CHASSIS_ZERO_FORCE,                     // 底盘零力模式
  CHASSIS_NO_MOVE,                        // 底盘保持不动
  CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW,     // 底盘跟随云台偏航
} chassis_mode_e;

typedef enum
{
  NORMAL, // 底盘正常状态
  OVER_TURN, // 底盘翻倒
  OVER_TURNING, // 底盘正在翻身
  READY_TO_JUMP, // 准备跳跃
  GATHER_STRENGTH, // 跳跃蓄力
  TAKE_OFF_TO_JUMP, // 起跳伸腿
  LANDING_CUSHIONING, // 落地缓冲
  ABOVE_GROUND, // 底盘离地
} chassis_fsm_mode_e;

/* Struct --------------------------------------------------------------------*/
typedef struct
{
  const RC_ctrl_t * chassis_RC; // 遥控器数据指针
  const INS_t *chassis_INS_point;
  FSM_t FSM; // 底盘状态切换状态机
  Slope_t Slope_Velocity_Speed; // 速度斜坡函数

  Class_Filter_Fourier Filter_Fourier_TL;
  Class_Filter_Fourier Filter_Fourier_TR;
  PID_control PID_legL; // 左腿长度 PID：Now 为运动学计算的 L0，Target 来自遥控器，Out 为左腿支撑力
  PID_control PID_legR; // 右腿长度 PID：Now 为运动学计算的 L0，Target 来自遥控器，Out 为右腿支撑力
  PID_control PID_yaw; // 偏航 PID：Now 为 INS.YawTotalAngle，Target 来自遥控器，Out 为偏航补偿
  PID_control PID_roll; // 横滚 PID：Now 为 INS.Roll，Target 为 0，Out 为左右腿支撑力补偿
  PID_control PID_tp; // 腿部姿态 PID：Target 为 0
  Motor_DM_Normal Motor_Joint[4];  // 右腿：0、1；左腿：3、2
  Motor_DM_Normal Motor_Wheel[2];  // 右轮：0；左轮：1

  float Target_Velocity;// 底盘目标速度 m/s
  float Target_X;// 底盘目标位置 m
  float Target_Yaw;// 底盘目标偏航角
  float Target_Roll;// 底盘目标横滚角
  float Target_Theta;
  float Target_Leg_l;// 左腿目标长度
  float Target_Leg_r;// 右腿目标长度
  //float Target_leg;// 目标腿长
  //float last_Target_leg;

  float Ref_X;
  float Velocity;
  // float X_filter;// 滤波后的底盘位置 m
  // float Velocity_filter;// 滤波后的底盘速度 m/s

  // float pitch_r;
  // float d_pitch_r;
  // float pitch_l;
  // float d_pitch_l;
  float pitch;
  float d_pitch;
  float roll;
  float total_yaw;
  float theta_err;// 两腿夹角误差

  // float Yaw_turn_T;// 偏航轴补偿
  // float roll_f0;// 横滚轴补偿
  // float leg_tp;// 腿部力矩补偿

  float T_L; // 左轮转矩
  float Tp_L; // 左腿关节转矩
  float T_R; // 右轮转矩
  float Tp_R; // 右腿关节转矩

} chassis_move_t;


/* Function Declaration ------------------------------------------------------*/
void chassis_motor_send_timing_callback(void);

/* Function ------------------------------------------------------------------*/
extern chassis_move_t chassis_move;
extern float leg_control_channel;
#endif //MY_WHEEL_LEG_ENGINE_TASK_H