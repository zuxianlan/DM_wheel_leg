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
        // data[0] = chassis_move.roll;
        // data[1] = chassis_move.pitch;
        // data[2] = chassis_move.d_pitch;
        // data[3] = right_vmc_leg.INS_point->Gyro[0];

        // data[2] = chassis_move.chassis_RC->RC.ch[1];
        // data[3] = chassis_move.chassis_RC->RC.ch[2];
        // data[4] = chassis_move.chassis_RC->RC.ch[3];
        // data[5] = chassis_move.chassis_RC->RC.ch[4];

        // data[2] = chassis_move.Motor_Joint[0].Rx_Data.Control_Status;
        // data[3] = chassis_move.Motor_Joint[0].Rx_Data.Now_Angle;
        // data[4] = right_vmc_leg.phi1;
        // data[5] = chassis_move.Motor_Joint[1].Rx_Data.Now_Angle;
        // data[6] = right_vmc_leg.phi4;

        // data[0] = chassis_move.Motor_Joint[0].Rx_Data.Now_Omega;
        // data[1] = chassis_move.Motor_Joint[1].Rx_Data.Now_Omega;
        // data[2] = chassis_move.Motor_Joint[3].Rx_Data.Control_Status;
        // data[3] = chassis_move.Motor_Joint[3].Rx_Data.Now_Angle;
        // data[4] = left_vmc_leg.phi1;
        // data[5] = chassis_move.Motor_Joint[2].Rx_Data.Now_Angle;
        // data[6] = left_vmc_leg.phi4;

        //data[2] = right_vmc_leg.phi1;
        data[3] = left_vmc_leg.phi1;
        //data[4] = right_vmc_leg.phi4;
        data[5] = left_vmc_leg.phi4;
        //data[6] = right_vmc_leg.theta;
        data[7] = left_vmc_leg.theta;

        // data[2] = right_vmc_leg.L0;
        // data[3] = left_vmc_leg.L0;
        // data[4] = chassis_move.Target_Leg_l;
        // data[5] = chassis_move.Motor_Joint[3].Control_Torque;

        // data[0] = chassis_move.Motor_Joint[3].Control_Torque;
        // data[1] = chassis_move.Motor_Joint[3].Rx_Data.Now_Torque;
        // data[2] = chassis_move.Motor_Joint[2].Control_Torque;
        // data[3] = chassis_move.Motor_Joint[2].Rx_Data.Now_Torque;
        // data[4] = leg_control_channel;

        VOFA_Transmit_JustFloat(data, 8);
        osDelay(5);
    }
}




