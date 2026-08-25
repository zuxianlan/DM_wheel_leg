/**
******************************************************************************
  * @file           : ChassisL_Task.c
  * @author         : zhuhechen
  * @brief          : 左腿计算任务，参考gagami的代码
  * @attention      : None
  * @date           : 2026/7/26
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/

#include "ChassisL_Task.h"

#include "Engine_Task.h"
#include "lqr_k_calc.h"
#include "VMC&LQR_Calc.h"

/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/
vmc_leg_t left_vmc_leg;
lqr_leg_t left_lqr_leg;
/* Function Declaration ------------------------------------------------------*/
static void chassisL_feedback_update(chassis_move_t *chassis, vmc_leg_t *vmc);
static void chassisL_control_loop(chassis_move_t *chassis, vmc_leg_t *vmc);
/* Function ------------------------------------------------------------------*/

void ChassisL_Task(void)
{
  osDelay(1000);
  left_vmc_leg.INS_point = get_INS_point();
  while (1)
  {
    chassisL_feedback_update(&chassis_move, &left_vmc_leg);
    chassisL_control_loop(&chassis_move, &left_vmc_leg);
    vTaskDelay(1);
  }
}

/**
 * @brief 左腿反馈数据更新：将电机反馈写入 vmc 结构体
 * @param chassis  全局底盘数据指针
 * @param vmc      左腿 VMC 结构体指针
 */
static void chassisL_feedback_update(chassis_move_t *chassis, vmc_leg_t *vmc)
{
  // 左腿关节电机
  // 编码器零位到运动学零位需要加上偏移
  vmc->phi1    = chassis->Motor_Joint[2].Rx_Data.Now_Angle + PI*8.0f + PI/2.0f;
  vmc->phi4    = chassis->Motor_Joint[3].Rx_Data.Now_Angle + PI/2.0f;
  vmc->d_phi1  = chassis->Motor_Joint[2].Rx_Data.Now_Omega;
  vmc->d_phi4  = chassis->Motor_Joint[3].Rx_Data.Now_Omega;
  // vmc->phi1    = -(chassis->Motor_Joint[2].Rx_Data.Now_Angle + PI*8.0f + PI/2.0f);
  // vmc->phi4    = -(chassis->Motor_Joint[3].Rx_Data.Now_Angle + PI/2.0f);
  // vmc->d_phi1  = chassis->Motor_Joint[2].Rx_Data.Now_Omega;
  // vmc->d_phi4  = chassis->Motor_Joint[3].Rx_Data.Now_Omega;

}

/**
 * @brief 左腿LQR控制计算：计算轮转矩 T 和腿关节转矩 Tp
 * @param chassis  全局底盘数据指针
 * @param vmc      左腿 VMC 结构体指针
 *
 *   x[0] = theta   (虚拟杆长与竖直方向的夹角)
 *   x[1] = d_theta
 *   x[2] = x       (轮子走过的距离)
 *   x[3] = dx
 *   x[4] = pitch   (机体倾斜角度)
 *   x[5] = d_pitch
 *
 */
static void chassisL_control_loop(chassis_move_t *chassis, vmc_leg_t *vmc)
{
  //计算腿长l0以及状态变量theta d_theta
  VMC_Calc_1(vmc, CHASSIS_DT);

  // 计算不同腿长下的LQR增益矩阵K
  float LQR_K_L[2][6];
  lqr_k_calc(vmc->L0, left_lqr_leg.lqr_K);
  for (int i = 0; i < 6; i++)
  {
    for (int j = 0; j < 2; j++)
    {
      LQR_K_L[j][i] = left_lqr_leg.lqr_K[i*2 + j];
    }
  }

  /*******************LQR计算输出*****************/
  //轮电机力矩
  chassis->T_L = (LQR_K_L[0][0]*(vmc->theta)
              +LQR_K_L[0][1]*(vmc->d_theta)
              +LQR_K_L[0][2]*(chassis->Ref_X - chassis->Target_X)
              +LQR_K_L[0][3]*(chassis->Velocity - chassis->Target_Velocity)
              +LQR_K_L[0][4]*(chassis->pitch)*0.3f
              +LQR_K_L[0][5]*(chassis->d_pitch));

  //髋关节两个电机力矩
  chassis->Tp_L = (LQR_K_L[1][0]*(vmc->theta)
              +LQR_K_L[1][1]*(vmc->d_theta)
              +LQR_K_L[1][2]*(chassis->Ref_X - chassis->Target_X)
              +LQR_K_L[1][3]*(chassis->Velocity - chassis->Target_Velocity)
              +LQR_K_L[1][4]*(chassis->pitch)*0.3f
              +LQR_K_L[1][5]*(chassis->d_pitch));

  // 输出滤波
  Filter_Fourier_Set_Now(&chassis->Filter_Fourier_TL, chassis->T_L);
  Filter_Fourier_TIM_Calculate_PeriodElapsedCallback(&chassis->Filter_Fourier_TL);
  chassis->T_L = chassis->Filter_Fourier_TL.Out - chassis->PID_yaw.Out;

  if (left_vmc_leg.theta<PI/2 && left_vmc_leg.theta> -PI/2)
  {
    vmc->Tp = chassis->Tp_L + chassis->PID_tp.Out;
  }
  else
  {
    vmc->Tp = 0;
  }
  VMC_Calc_2(vmc);
}