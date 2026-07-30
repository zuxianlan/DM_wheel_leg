/**
******************************************************************************
  * @file           : ChassisR_Task.c
  * @author         : zhuhechen
  * @brief          : 根据gagami改编
  * @attention      : None
  * @date           : 2026/7/26
  ******************************************************************************
  */
#ifndef MY_WHEEL_LEG_ENGINE_TASK_H
#define MY_WHEEL_LEG_ENGINE_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "fsm.h"
#include "INS_Task.h"
#include "open_source_4010.h"
#include "PID_Control.h"
#include "remote_control.h"
#include "slope.h"

/* Define --------------------------------------------------------------------*/
#define CHASSIS_DT  0.001f  // 控制周期 1ms
//摇杆死区
#define RC_to_Chassis_Yaw_Gain -0.001f
#define RC_to_Chassis_Leg_Gain 0.0001f
#define DR16_Rocker_Dead_Zone 0.03f
//最大速度
#define MAX_Velocity 0.5f
/* Enum ----------------------------------------------------------------------*/
typedef enum
{
  CHASSIS_ZERO_FORCE,                     //底盘无力
  CHASSIS_NO_MOVE,                        //底盘保持不动
  CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW,     //正常步兵底盘跟随云台
} chassis_mode_e;

typedef enum
{
  NORMAL, // 底盘正常行为
  OVER_TURN, // 底盘翻倒
  OVER_TURNING, // 底盘翻到自救中
  READY_TO_JUMP, // 准备跳跃
  GATHER_STRENGTH, // 蓄力准备跳跃
  TAKE_OFF_TO_JUMP, // 伸展进行跳跃
  LANDING_CUSHIONING, // 着陆缓冲
  ABOVE_GROUND, // 底盘离开地面
} chassis_fsm_mode_e;

/* Struct --------------------------------------------------------------------*/
typedef struct
{
  const RC_ctrl_t *chassis_RC; //底盘使用的遥控器指针, the point to remote control
  const INS_t *chassis_INS_point;
  FSM_t FSM; // 底盘状态机切换函数
  Slope_t Slope_Velocity_Speed; //斜坡函数

  // Class_Filter_Fourier Filter_Fourier_TL;
  // Class_Filter_Fourier Filter_Fourier_TR;
  PID_control PID_legL; // 左腿变腿长pid   Now：正运动学解出的的L0 Target：遥控器输入 Out：左腿的径向力
  PID_control PID_legR; // 右腿变腿长pid   Now：正运动学解出的的L0 Target：遥控器输入 Out：右腿的径向力
  PID_control PID_yaw; // 偏航角pid       Now：INS.YawTotalAngle Target：遥控器输入 Out：左右轮力矩
  PID_control PID_roll; // 横滚角pid      Now：INS.Roll          Target：0         Out：左右轮力矩
  //PID_control PID_tp; // 防劈叉pid      Now：                  Target：0         Out：
  Motor_Open_Source_4010 Motor_Joint[4];  //左腿：0 1      右腿：2 3
  Motor_Open_Source_4010 Motor_Wheel[2];  //左腿：0        右腿：1

  float Target_Velocity;//期望速度 m/s
  float Target_X;//期望位置 m
  float Target_Yaw;//期望Yaw角
  float Target_Roll;//期望Roll角
  float Target_Leg_l;//期望左腿长
  float Target_Leg_r;//期望右腿长
  //float Target_leg;//期望腿长
  //float last_Target_leg;

  float Ref_X;
  float Velocity;
  // float X_filter;//滤波后车体位置 m
  // float Velocity_filter;//滤波后车体速度 m/s

  // float pitch_r;
  // float d_pitch_r;
  // float pitch_l;
  // float d_pitch_l;
  float pitch;
  float d_pitch;
  float roll;
  float total_yaw;
  //float theta_err;//两腿夹角误差

  // float Yaw_turn_T;//yaw轴补偿
  // float roll_f0;//roll轴补偿
  // float leg_tp;//防劈叉补偿

  float T_L; // 轮电机转矩
  float Tp_L; // 髋关节转矩
  float T_R; // 轮电机转矩
  float Tp_R; // 髋关节转矩

} chassis_move_t;

// // 整体数据
// typedef struct
// {
//
//   float Target_X;
//   float Target_Velocity;
//   float Target_Yaw;
//   float Target_Roll;
//   float Target_Theta;
// } leg_control_t;

/* Function Declaration ------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/
extern chassis_move_t chassis_move;
#endif //MY_WHEEL_LEG_ENGINE_TASK_H