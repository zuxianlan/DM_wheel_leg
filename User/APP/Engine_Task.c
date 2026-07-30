/**
******************************************************************************
  * @file           : ChassisR_Task.c
  * @author         : zhuhechen
  * @brief          : 根据gagami改编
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
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/
chassis_move_t chassis_move;
chassis_mode_e chassis_mode;
/* Function Declaration ------------------------------------------------------*/
static void chassis_move_init(chassis_move_t *chassis_move_init);
static void chassis_feedback_update(chassis_move_t *chassis);
static void chassis_mode_set(chassis_move_t *chassis);
static void chassis_set_contorl(chassis_move_t *chassis);
static void chassis_control_loop(chassis_move_t *chassis, vmc_leg_t *vmcl, vmc_leg_t *vmcr);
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
        chassis_set_contorl(&chassis_move);
        chassis_control_loop(&chassis_move, &left_vmc_leg, &right_vmc_leg);
        chassis_output_to_motor(&chassis_move, &left_vmc_leg, &right_vmc_leg);
        vTaskDelay(1);
    }
}

/**
 * @brief 底盘初始化
 * @param
 * @param
 */
static void chassis_move_init(chassis_move_t *chassis_move_init)
{
    //遥控器数据指针获取
    chassis_move_init->chassis_RC = get_remote_control_point();

    //陀螺仪指针
    chassis_move_init->chassis_INS_point = get_INS_point();

    slope_init(&chassis_move_init->Slope_Velocity_Speed,5.0f / 5000.0f, 5.0f / 5000.0f,Slope_First_REAL);

    chassis_move_init->PID_yaw.Target = 0.0f;
    chassis_move_init->Target_X = 0.0f;

    /* 前
     * 0 2
     * 1 3
     * 左右轮腿电机初始化
     */
    Motor_Open_Source_4010_Init(&chassis_move_init->Motor_Joint[0], &hfdcan1, Motor_ID_0x103, Motor_DJI_Control_Method_TORQUE, -5.78f, Motor_CalcRevVolt4010, 20.0f, 7.0f, -1);
    Motor_Open_Source_4010_Init(&chassis_move_init->Motor_Joint[1], &hfdcan1, Motor_ID_0x102, Motor_DJI_Control_Method_TORQUE, 6.75f,  Motor_CalcRevVolt4010, 20.0f, 7.0f, 1);
    Motor_Open_Source_4010_Init(&chassis_move_init->Motor_Wheel[0], &hfdcan1, Motor_ID_0x101, Motor_DJI_Control_Method_TORQUE, 0.0f,  Motor_CalcRevVolt2804, 50.0f, 7.0f, -1);
    Motor_Open_Source_4010_Init(&chassis_move_init->Motor_Joint[2], &hfdcan2, Motor_ID_0x101, Motor_DJI_Control_Method_TORQUE, -5.41f, Motor_CalcRevVolt4010, 20.0f, 7, 1);
    Motor_Open_Source_4010_Init(&chassis_move_init->Motor_Joint[3], &hfdcan2, Motor_ID_0x102, Motor_DJI_Control_Method_TORQUE, 5.98f, Motor_CalcRevVolt4010, 20.0f, 7, -1);
    Motor_Open_Source_4010_Init(&chassis_move_init->Motor_Wheel[1], &hfdcan2, Motor_ID_0x103, Motor_DJI_Control_Method_TORQUE, 0.0f,  Motor_CalcRevVolt2804, 50.0f, 7.0f, -1);

    //机体pid初始化
    PID_Init(&chassis_move_init->PID_legL, 300.0f, 50.0f, 3000.0f, 0.0f, 10.0f, 90.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_legR, 300.0f, 50.0f, 3000.0f, 0.0f, 10.0f, 90.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    //PID_Init(&chassis_move_init->PID_tp, 1.5f, 0.0f, 0.1f, 0.0f, 0.0f, 2.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_roll, 100.0f, 0.0f, 10.0f, 0.0f, 0.0f, 90.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);
    PID_Init(&chassis_move_init->PID_yaw, 5.0f, 0.0f, 0.2f, 0.0f, 0.0f, 1.0f, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE);

}

/**
 * @brief 机体状态数据更新
 * @param chassis  全局底盘数据指针
 */
static void chassis_feedback_update(chassis_move_t *chassis)
{
    chassis->pitch = chassis->chassis_INS_point->Pitch;
    chassis->d_pitch = chassis->chassis_INS_point->Gyro[0];

    chassis->total_yaw = chassis->chassis_INS_point->YawTotalAngle;
    chassis->roll = chassis->chassis_INS_point->Roll;
    //chassis->theta_err =vmc->theta - right_leg.theta;

    chassis_move.Velocity = (chassis_move.Motor_Wheel[0].Rx_Data.Now_Omega) * (0.0203f);
    chassis_move.Ref_X += chassis_move.Velocity * (CHASSIS_DT);
}

/**
 * @brief 底盘模式选择
 *
 * @param chassis  全局底盘数据指针
 * @return
 */
static void chassis_mode_set(chassis_move_t *chassis)
{
    if (chassis == NULL) {return;}
    if (switch_is_down(chassis->chassis_RC->RC.sw[1]))
    {
        chassis_mode = CHASSIS_ZERO_FORCE;
    }
    else
    {
        //FSM_TIM_Calculate_PeriodElapsedCallback_Chassis(&chassis_move.FSM);
        if (switch_is_mid(chassis->chassis_RC->RC.sw[3])&&
            switch_is_down(chassis->chassis_RC->RC.sw[1])&&
            switch_is_up(chassis->chassis_RC->RC.sw[2])&&
            switch_is_up(chassis->chassis_RC->RC.sw[4]))
        {
            chassis_mode = CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW;
        }

    }
}

/**
 * @brief 底盘目标值设定
 * @param
 * @return
 */
static void chassis_set_contorl(chassis_move_t *chassis)
{
  if (chassis == NULL)  {return;}
  if (chassis_mode == CHASSIS_ZERO_FORCE)
  {
    // 设定目标位移
    chassis->Target_X = chassis->Ref_X;
    PID_Clear_Out(&chassis->PID_yaw);
    PID_Clear_Out(&chassis->PID_roll);
    //PID_Clear_Out(&chassis->PID_tp);
    PID_Clear_Out(&chassis->PID_legL);
    PID_Clear_Out(&chassis->PID_legR);

  }
  else if (chassis_mode == CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW)
  {
      float vx_channel = 0, vy_channel = 0, vz_channel = 0;
      vx_channel = chassis->chassis_RC->RC.ch[2];
      vy_channel = chassis->chassis_RC->RC.ch[1];
      vz_channel = chassis->chassis_RC->RC.ch[3];
      //死区限制，因为遥控器可能存在差异 摇杆在中间，其值不为0
      vx_channel = Float_Math_Abs(vx_channel) > DR16_Rocker_Dead_Zone ? vx_channel : 0.0f;
      vy_channel = Float_Math_Abs(vy_channel) > DR16_Rocker_Dead_Zone ? vy_channel : 0.0f;
      vz_channel = Float_Math_Abs(vz_channel) > DR16_Rocker_Dead_Zone ? vz_channel : 0.0f;

      // 设定速度
      chassis_move.Target_Velocity = vx_channel * MAX_Velocity;
      // 设定转角
      chassis_move.Target_Yaw = vy_channel*RC_to_Chassis_Yaw_Gain;
      // 设定横滚角
      chassis_move.Target_Roll = 0.0f;
      // 设定theta_err
      //chassis_move.Target_Theta = 0.0f;
      // 设定左腿长
      chassis_move.Target_Leg_l = vz_channel * RC_to_Chassis_Leg_Gain;
      //设定右腿长
      chassis_move.Target_Leg_r = vz_channel * RC_to_Chassis_Leg_Gain;

      chassis_control_loop(chassis, &left_vmc_leg, &right_vmc_leg);
  }
}

/**
 * @brief 底盘模式选择 pid计算
 * @param
 * @return
 */
static void chassis_control_loop(chassis_move_t *chassis, vmc_leg_t *vmcl, vmc_leg_t *vmcr)
{
  // 设定速度
  chassis->Slope_Velocity_Speed.Target = chassis->Target_Velocity;
  chassis->Slope_Velocity_Speed.Now_Real = chassis->Velocity;
  slope_calc(&chassis->Slope_Velocity_Speed);
  chassis->Target_Velocity = chassis->Slope_Velocity_Speed.Out;
  Math_Constrain(&chassis->Target_Velocity, -MAX_Velocity, MAX_Velocity);

  // 设定转角
  chassis->PID_yaw.Target += chassis->Target_Yaw;
  chassis->PID_yaw.Now = chassis->chassis_INS_point->YawTotalAngle;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_yaw);

  // 设定横滚角
  chassis->PID_roll.Target = chassis->Target_Roll;
  Math_Constrain(&chassis->PID_roll.Target, -PI/10.0f, PI/10.0f);
  chassis->PID_roll.Now = chassis->chassis_INS_point->Roll;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_roll);

  // 设定theta_err
  // chassis->PID_tp.Target = variable->Target_Theta;
  // Math_Constrain(&chassis->PID_tp.Target, -PI/6.0f, PI/6.0f);
  // chassis->PID_tp.Now = chassis->theta_err;
  // PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_tp);

  // 设定左腿长
  chassis->PID_legL.Target = chassis->PID_legL.Target + chassis->Target_Leg_l;
  Math_Constrain(&chassis->PID_legL.Target, 0.06f, 0.12f);
  chassis->PID_legL.Now = vmcl->L0;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_legL);

  //设定右腿长
  chassis->PID_legR.Target = chassis->PID_legR.Target + chassis->Target_Leg_r;
  Math_Constrain(&chassis->PID_legR.Target, 0.06f, 0.12f);
  chassis->PID_legR.Now = vmcr->L0;
  PID_TIM_Adjust_PeriodElapsedCallback(&chassis->PID_legR);

  // if (chassis->FSM.Now_Status == ABOVE_GROUND)
  // {
  //   PID_Clear_Out(&chassis->PID_yaw);
  //   PID_Clear_Out(&chassis->PID_roll);
  // }

  vmcr->F0 = -10.5f / arm_cos_f32(vmcr->theta) - chassis->PID_legR.Out - chassis->PID_roll.Out;
  vmcl->F0 = -10.5f / arm_cos_f32(vmcl->theta) - chassis->PID_legL.Out + chassis->PID_roll.Out;
  // 设定目标位移
  chassis->Target_X = chassis->Target_X + chassis->Target_Velocity*(CHASSIS_DT);
}

/**
 * @brief 输出到电机
 * @param
 * @return
 */
static void chassis_output_to_motor(chassis_move_t *chassis, vmc_leg_t *vmcr, vmc_leg_t *vmcl)
{
    chassis->Motor_Joint[2].Target_Torque = vmcr->torque_set[0];
    chassis->Motor_Joint[3].Target_Torque = -vmcr->torque_set[1];
    chassis->Motor_Wheel[1].Target_Torque = chassis->T_R;
    Motor_Open_Source_4010_TIM_Calculate_PeriodElapsedCallback(&chassis->Motor_Joint[2]);
    Motor_Open_Source_4010_TIM_Calculate_PeriodElapsedCallback(&chassis->Motor_Joint[3]);
    Motor_Open_Source_4010_TIM_Calculate_PeriodElapsedCallback(&chassis->Motor_Wheel[1]);

    chassis->Motor_Joint[0].Target_Torque = -vmcl->torque_set[0];
    chassis->Motor_Joint[1].Target_Torque = -vmcl->torque_set[1];
    chassis->Motor_Wheel[0].Target_Torque = -chassis->T_L;
    Motor_Open_Source_4010_TIM_Calculate_PeriodElapsedCallback(&chassis->Motor_Joint[0]);
    Motor_Open_Source_4010_TIM_Calculate_PeriodElapsedCallback(&chassis->Motor_Joint[1]);
    Motor_Open_Source_4010_TIM_Calculate_PeriodElapsedCallback(&chassis->Motor_Wheel[0]);

}