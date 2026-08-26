#include "Engine_Task.h"
#include "Uart_Send_Task.h"

#include "ChassisL_Task.h"
#include "ChassisR_Task.h"
#include "Vofa.h"

void UART_Send_Task(void)
{
    VOFA_Init(&huart7);
    while (1)
    {
        float data[8];
        data[0] = chassis_move.pitch;
        data[1] = chassis_move.d_pitch;
        data[2] = chassis_move.roll;
        data[3] = chassis_move.chassis_INS_point->Gyro[0];
        // data[3] = right_vmc_leg.INS_point->Gyro[0];

        // data[2] = chassis_move.chassis_RC->RC.ch[1];
        // data[3] = chassis_move.chassis_RC->RC.ch[2];
        // data[4] = chassis_move.chassis_RC->RC.ch[3];
        // data[5] = chassis_move.chassis_RC->RC.ch[4];

        // data[2] = chassis_move.Motor_Joint[0].Rx_Data.Control_Status;
        // data[3] = chassis_move.Motor_Joint[2].Rx_Data.Now_Angle;
        // data[4] = left_vmc_leg.phi1;
        // data[5] = chassis_move.Motor_Joint[3].Rx_Data.Now_Angle;
        // data[6] = left_vmc_leg.phi4;

        // data[0] = chassis_move.Motor_Joint[0].Rx_Data.Now_Omega;
        // data[1] = chassis_move.Motor_Joint[1].Rx_Data.Now_Omega;
        // data[2] = right_vmc_leg.d_phi1;
        // data[3] = right_vmc_leg.d_phi4;
        //data[4] = left_vmc_leg.phi4;

        // data[0] = right_vmc_leg.phi1;
        // data[1] = right_vmc_leg.d_phi1;
        // data[2] = right_vmc_leg.phi4;
        // data[3] = right_vmc_leg.d_phi4;

        // data[0] = left_vmc_leg.phi1;
        // data[1] = left_vmc_leg.d_phi1;
        // data[2] = left_vmc_leg.phi4;
        // data[3] = left_vmc_leg.d_phi4;

        // data[0] = chassis_move.Target_Yaw;
        // data[1] = chassis_move.Target_Velocity;
        // data[2] = chassis_move.Target_Leg_l;
        // data[3] = right_vmc_leg.theta;
        // data[4] = left_vmc_leg.theta;
        //data[5] = chassis_move.Motor_Joint[3].Control_Torque;

        // data[0] = chassis_move.Motor_Joint[0].Control_Torque;
        // data[1] = chassis_move.Motor_Joint[1].Control_Torque;
        // data[2] = chassis_move.Target_Leg_r;
        // data[3] = right_vmc_leg.L0;
        // data[4] = chassis_move.Motor_Joint[2].Control_Torque;
        // data[5] = chassis_move.Motor_Joint[3].Control_Torque;
        // data[6] = chassis_move.Target_Leg_l;
        // data[7] = left_vmc_leg.L0;

        // data[0] = chassis_move.Motor_Wheel[0].Rx_Data.Control_Status;
        // data[1] = chassis_move.Motor_Wheel[1].Rx_Data.Control_Status;
        // data[2] = chassis_move.Motor_Joint[0].Rx_Data.Control_Status;
        // data[3] = chassis_move.Motor_Joint[1].Rx_Data.Control_Status;
        // data[4] = chassis_move.Motor_Joint[2].Rx_Data.Control_Status;
        // data[5] = chassis_move.Motor_Joint[3].Rx_Data.Control_Status;
        VOFA_Transmit_JustFloat(data, 8);
        osDelay(5);
    }
}




