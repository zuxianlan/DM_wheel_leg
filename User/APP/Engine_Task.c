/**
******************************************************************************
  * @file           : ChassisR_Task.c
  * @author         : zhuhechen
  * @brief          : 基于 gagami 代码修改的底盘主控任务
  * @attention      : None
  * @date           : 2026/7/26
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "Engine_Task.h"
#include "cmsis_os.h"
#include "VMC&LQR_Calc.h"
#include "ChassisL_Task.h"
#include "ChassisR_Task.h"
#include "motor_dm.h"
#include "user_lib.h"
#include "Vofa.h"
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/
chassis_move_t chassis_move;
chassis_mode_e chassis_mode;
static volatile uint8_t chassis_motor_send_ready;
static volatile uint8_t chassis_motor_send_index = 0;
float leg_control_channel;
/* Function Declaration ------------------------------------------------------*/
static void chassis_move_init(chassis_move_t *chassis_move_init);
static void chassis_feedback_update(chassis_move_t *chassis);
static void chassis_mode_set(chassis_move_t *chassis);
static void chassis_set_control(chassis_move_t *chassis);
static void chassis_control_loop(chassis_move_t *chassis, vmc_leg_t *vmcr, vmc_leg_t *vmcl);
static void chassis_output_to_motor(chassis_move_t *chassis, vmc_leg_t *vmcr, vmc_leg_t *vmcl);
/* Function ------------------------------------------------------------------*/
void Engine_Task(void const * argument)
{
    osDelay(1000);
    chassis_move_init(&chassis_move);
    while(1)
    {
        chassis_mode_set(&chassis_move);
        chassis_feedback_update(&chassis_move);
        chassis_set_control(&chassis_move);
        chassis_output_to_motor(&chassis_move, &right_vmc_leg, &left_vmc_leg);
        vTaskDelay(2);
    }
}

/**
 * @brief 底盘初始化
 * @param
 * @param
 */
static void chassis_move_init(chassis_move_t *chassis_move_init)
{
    // 获取遥控器数据指针
    chassis_move_init->chassis_RC = get_remote_control_point();

    // 获取姿态数据指针
    chassis_move_init->chassis_INS_point = get_INS_point();

    slope_init(&chassis_move_init->Slope_Velocity_Speed,5.0f / 5000.0f, 5.0f / 5000.0f, Slope_First_REAL);

    chassis_move_init->PID_yaw.Target = 0.0f;
    chassis_move_init->Target_X = 0.0f;
    chassis_move_init->Target_Leg_l = 0.15f;   // 默认腿长
    chassis_move_init->Target_Leg_r = 0.15f;

    /* 电机布局：
     * 3 0
     * 2 1
     * 关节电机初始化：右侧使用 FDCAN1，左侧使用 FDCAN2
     */
    Motor_DM_Normal_Init(&chassis_move_init->Motor_Joint[0], &hfdcan1, 0x03, 0x06, Motor_DM_Control_Method_NORMAL_MIT,12.5f, 30.0f, 10.0f, 3.0f);
    Motor_DM_Normal_Init(&chassis_move_init->Motor_Joint[1], &hfdcan1, 0x04, 0x08, Motor_DM_Control_Method_NORMAL_MIT,12.5f, 30.0f, 10.0f, 3.0f);
    Motor_DM_Normal_Init(&chassis_move_init->Motor_Joint[2], &hfdcan2, 0x03, 0x06, Motor_DM_Control_Method_NORMAL_MIT,12.5f, 30.0f, 10.0f, 3.0f);
    Motor_DM_Normal_Init(&chassis_move_init->Motor_Joint[3], &hfdcan2, 0x04, 0x08, Motor_DM_Control_Method_NORMAL_MIT,12.5f, 30.0f, 10.0f, 3.0f);
    // 轮毂电机初始化
    Motor_DM_Normal_Init(&chassis_move_init->Motor_Wheel[0], &hfdcan1, 0x00, 0x01, Motor_DM_Control_Method_NORMAL_MIT,12.5f, 45.0f, 10.0f, 3.0f);
    Motor_DM_Normal_Init(&chassis_move_init->Motor_Wheel[1], &hfdcan2, 0x00, 0x01, Motor_DM_Control_Method_NORMAL_MIT,12.5f, 45.0f, 10.0f, 3.0f);

    //低通滤波
    Filter_Fourier_Init(&chassis_move_init->Filter_Fourier_TL, 0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 1.0f, 0.0f, 1000.0f);
    Filter_Fourier_Init(&chassis_move_init->Filter_Fourier_TR, 0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 1.0f, 0.0f, 1000.0f);

    // 底盘 PID 初始化
    PID_Init(&chassis_move_init->PID_legR, 550.0f, 10.0f, 20.0f, 0.0f, 10.0f, 150.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_legL, 550.0f, 10.0f, 20.0f, 0.0f, 10.0f, 150.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_tp, 5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_roll, 5.0f, 0.0f, 1.0f, 0.0f, 0.0f, 90.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_yaw, 2.5f, 0.0f, 0.3f, 0.0f, 0.0f, 1.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);

    // 使能电机
    Motor_DM_Normal_CAN_Send_Enable(&chassis_move_init->Motor_Joint[0]);
    Motor_DM_Normal_CAN_Send_Enable(&chassis_move_init->Motor_Joint[1]);
    Motor_DM_Normal_CAN_Send_Enable(&chassis_move_init->Motor_Joint[2]);
    Motor_DM_Normal_CAN_Send_Enable(&chassis_move_init->Motor_Joint[3]);
    Motor_DM_Normal_CAN_Send_Enable(&chassis_move_init->Motor_Wheel[0]);
    Motor_DM_Normal_CAN_Send_Enable(&chassis_move_init->Motor_Wheel[1]);
}

/**
 * @brief 更新底盘反馈数据
 * @param chassis 底盘全局数据指针
 */
static void chassis_feedback_update(chassis_move_t *chassis)
{
    chassis->pitch = chassis->chassis_INS_point->Pitch;
    chassis->d_pitch = chassis->chassis_INS_point->Gyro[1];
    chassis->total_yaw = chassis->chassis_INS_point->YawTotalAngle;
    chassis->roll = chassis->chassis_INS_point->Roll;
    // chassis->pitch = 0.0f;
    // chassis->d_pitch = 0.0f;
    // chassis->total_yaw = 0.0f;
    // chassis->roll = 0.0f;

    chassis->theta_err = -left_vmc_leg.theta + right_vmc_leg.theta;

    float v_r = chassis->Motor_Wheel[0].Rx_Data.Now_Omega * 0.0603f;
    float v_l = chassis->Motor_Wheel[1].Rx_Data.Now_Omega * 0.0603f;
    chassis_move.Velocity = (v_r + v_l) * 0.5f;
    chassis_move.Ref_X += chassis_move.Velocity * CHASSIS_DT;
}

/**
 * @brief 选择底盘模式
 *
 * @param chassis 底盘全局数据指针
 * @return
 */
static void chassis_mode_set(chassis_move_t *chassis)
{
    if (chassis == NULL) {return;}
    if (switch_is_mid(chassis->chassis_RC->RC.sw[3])&&
            switch_is_down(chassis->chassis_RC->RC.sw[1])&&
            switch_is_up(chassis->chassis_RC->RC.sw[2])&&
            switch_is_up(chassis->chassis_RC->RC.sw[4]))
    {
        chassis_mode = CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW;
    }
    else
    {
        chassis_mode = CHASSIS_ZERO_FORCE;
    }

}

/**
 * @brief 设置底盘目标值
 * @param
 * @return
 */
static void chassis_set_control(chassis_move_t *chassis)
{
  if (chassis == NULL)  {return;}
  if (chassis_mode == CHASSIS_ZERO_FORCE)
  {
    // 设置目标位置
    chassis->Target_X = chassis->Ref_X;
    PID_Clear_Out(&chassis->PID_yaw);
    PID_Clear_Out(&chassis->PID_roll);
    PID_Clear_Out(&chassis->PID_tp);
    PID_Clear_Out(&chassis->PID_legL);
    PID_Clear_Out(&chassis->PID_legR);

  }
  else if (chassis_mode == CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW)
  {
      float vx_channel = 0, vy_channel = 0, vz_channel = 0;
      vx_channel = chassis->chassis_RC->RC.ch[3];
      vy_channel = chassis->chassis_RC->RC.ch[4];
      vz_channel = chassis->chassis_RC->RC.ch[2];
      // 遥控器摇杆可能存在偏差，死区范围内的输入置零
      vx_channel = Float_Math_Abs(vx_channel) > DR16_Rocker_Dead_Zone ? vx_channel : 0.0f;
      vy_channel = Float_Math_Abs(vy_channel) > DR16_Rocker_Dead_Zone ? vy_channel : 0.0f;
      vz_channel = Float_Math_Abs(vz_channel) > DR16_Rocker_Dead_Zone ? vz_channel : 0.0f;

      // 设置速度
      chassis_move.Target_Velocity = vx_channel * MAX_Velocity;
      // 设置偏航目标
      chassis_move.Target_Yaw = vy_channel;
      // 设置横滚目标
      chassis_move.Target_Roll = 0.0f;
      // 设置 theta 误差目标
      chassis_move.Target_Theta = 0.0f;

      chassis_move.Target_Leg_l = vz_channel * RC_to_Chassis_Leg_Gain;
      chassis_move.Target_Leg_r = vz_channel * RC_to_Chassis_Leg_Gain;

      chassis_control_loop(chassis, &right_vmc_leg, &left_vmc_leg);
  }
}

/**
 * @brief 根据底盘模式执行 PID 控制
 * @param
 * @return
 */
static void chassis_control_loop(chassis_move_t *chassis, vmc_leg_t *vmcr, vmc_leg_t *vmcl)
{
  // 设置速度
  chassis->Slope_Velocity_Speed.Target = chassis->Target_Velocity;
  chassis->Slope_Velocity_Speed.Now_Real = chassis->Velocity;
  slope_calc(&chassis->Slope_Velocity_Speed);
  chassis->Target_Velocity = chassis->Slope_Velocity_Speed.Out;
  Math_Constrain(&chassis->Target_Velocity, -MAX_Velocity, MAX_Velocity);

  // 设置偏航目标
  chassis->PID_yaw.Target += chassis->Target_Yaw;
  chassis->PID_yaw.Now = chassis->chassis_INS_point->YawTotalAngle;
  //PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_yaw);

  // 设置横滚目标
  chassis->PID_roll.Target = chassis->Target_Roll;
  Math_Constrain(&chassis->PID_roll.Target, -PI/10.0f, PI/10.0f);
  chassis->PID_roll.Now = chassis->chassis_INS_point->Roll;
  //PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_roll);

  // 设置 theta 误差目标
  chassis->PID_tp.Target = chassis->Target_Theta;
  Math_Constrain(&chassis->PID_tp.Target, -PI/6.0f, PI/6.0f);
  chassis->PID_tp.Now = chassis->theta_err;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_tp);

  // 设置左腿长度目标
  chassis->PID_legL.Target += chassis->Target_Leg_l;
  Math_Constrain(&chassis->PID_legL.Target, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
  chassis->PID_legL.Now = vmcl->L0;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_legL);

  // 设置右腿长度目标
  chassis->PID_legR.Target += chassis->Target_Leg_r;
  Math_Constrain(&chassis->PID_legR.Target, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
  chassis->PID_legR.Now = vmcr->L0;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_legR);

  vmcr->F0 = LEG_MG / arm_cos_f32(vmcr->theta) + chassis->PID_legR.Out - chassis->PID_roll.Out;
  vmcl->F0 = LEG_MG / arm_cos_f32(vmcl->theta) + chassis->PID_legL.Out + chassis->PID_roll.Out;
  // vmcr->F0 = LEG_MG / arm_cos_f32(vmcr->theta) + chassis->PID_legR.Out;
  // vmcl->F0 = LEG_MG / arm_cos_f32(vmcl->theta) + chassis->PID_legL.Out;
  // 更新目标位置
  chassis->Target_X = chassis->Target_X + chassis->Target_Velocity*(CHASSIS_DT);
}

/**
 * @brief 输出底盘控制量到电机
 * @param
 * @return
 */
static void chassis_output_to_motor(chassis_move_t *chassis, vmc_leg_t *vmcr, vmc_leg_t *vmcl)
{
    if (chassis_mode == CHASSIS_ZERO_FORCE)
    {
        // 无力模式：所有电机输出力矩清零
        chassis->Motor_Joint[0].Control_Torque = 0.0f;
        chassis->Motor_Joint[1].Control_Torque = 0.0f;
        chassis->Motor_Wheel[0].Control_Torque = 0.0f;
        chassis->Motor_Joint[2].Control_Torque = 0.0f;
        chassis->Motor_Joint[3].Control_Torque = 0.0f;
        chassis->Motor_Wheel[1].Control_Torque = 0.0f;
    }
    else
    {
        // 右侧电机
        // chassis->Motor_Joint[0].Control_Torque = vmcr->torque_set[0];
        // chassis->Motor_Joint[1].Control_Torque = vmcr->torque_set[1];
        // //chassis->Motor_Wheel[0].Control_Torque = chassis->T_R;

        chassis->Motor_Joint[0].Control_Torque = float_constrain(vmcr->torque_set[0], -3.0f, 3.0f);
        chassis->Motor_Joint[1].Control_Torque = float_constrain(vmcr->torque_set[1], -3.0f, 3.0f);
        chassis->Motor_Wheel[0].Control_Torque = float_constrain(chassis->T_R, -1.5f, 1.5f);

        // chassis->Motor_Joint[0].Control_Torque = 0.0f;
        // chassis->Motor_Joint[1].Control_Torque = 0.0f;
        //chassis->Motor_Wheel[0].Control_Torque = 0.0f;


        // 左侧电机
        // chassis->Motor_Joint[2].Control_Torque = -vmcl->torque_set[1];
        // chassis->Motor_Joint[3].Control_Torque = -vmcl->torque_set[0];
        // //chassis->Motor_Wheel[1].Control_Torque = chassis->T_L;

        chassis->Motor_Joint[2].Control_Torque = float_constrain(-vmcl->torque_set[1], -3.0f, 3.0f);
        chassis->Motor_Joint[3].Control_Torque = float_constrain(-vmcl->torque_set[0], -3.0f, 3.0f);
        chassis->Motor_Wheel[1].Control_Torque = float_constrain(-chassis->T_L, -1.5f, 1.5f);

        // chassis->Motor_Joint[2].Control_Torque = 0.0f;
        // chassis->Motor_Joint[3].Control_Torque = 0.0f;
        //chassis->Motor_Wheel[1].Control_Torque = 0.0f;
    }
    chassis_motor_send_ready = 1;
}

/**
 * @brief 定时器发送函数
 * @param
 * @return
 */
void chassis_motor_send_timing_callback(void)
{
    if (chassis_motor_send_ready == 0)
    {
        return;
    }

    switch (chassis_motor_send_index)
    {
    case 0:
        Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&chassis_move.Motor_Joint[0]);
        Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&chassis_move.Motor_Joint[1]);
        Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&chassis_move.Motor_Joint[2]);
        Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&chassis_move.Motor_Joint[3]);
        break;
    case 2:
        Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&chassis_move.Motor_Wheel[0]);
        Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&chassis_move.Motor_Wheel[1]);
        break;
    default:
        break;
    }

    chassis_motor_send_index++;
    if (chassis_motor_send_index >= 3)
    {
        chassis_motor_send_index = 0;
    }
}