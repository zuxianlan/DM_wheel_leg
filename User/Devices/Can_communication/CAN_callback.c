#include "CAN_callback.h"
#include "Engine_Task.h"

/**
 * @brief FDCAN1报文回调函数
 *
 * @param Rx_Buffer FDCAN接收的信息结构体
 */
void CAN_Motor_Call_Back_FDCAN1(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    //左腿
    switch (Rx_Buffer->Header.Identifier)
    {
    case 0x103:
        Motor_Open_Source_4010_CAN_RxCpltCallback(&chassis_move.Motor_Joint[0], Rx_Buffer->Data);
        break;
    case 0x102:
        Motor_Open_Source_4010_CAN_RxCpltCallback(&chassis_move.Motor_Joint[1], Rx_Buffer->Data);
        break;
    case 0x101:
        Motor_Open_Source_4010_CAN_RxCpltCallback(&chassis_move.Motor_Wheel[0], Rx_Buffer->Data);
        break;
    }
}

/**
 * @brief FDCAN2报文回调函数
 *
 * @param Rx_Buffer FDCAN接收的信息结构体
 */
void CAN_Motor_Call_Back_FDCAN2(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    //右腿
    switch (Rx_Buffer->Header.Identifier)
    {
    case 0x101:
        Motor_Open_Source_4010_CAN_RxCpltCallback(&chassis_move.Motor_Joint[2], Rx_Buffer->Data);
        break;
    case 0x102:
        Motor_Open_Source_4010_CAN_RxCpltCallback(&chassis_move.Motor_Joint[3], Rx_Buffer->Data);
        break;
    case 0x103:
        Motor_Open_Source_4010_CAN_RxCpltCallback(&chassis_move.Motor_Wheel[1], Rx_Buffer->Data);
        break;
    }
}

/**
 * @brief FDCAN3报文回调函数
 *
 * @param Rx_Buffer FDCAN接收的信息结构体
 */
void CAN_Motor_Call_Back_FDCAN3(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    switch (Rx_Buffer->Header.Identifier)
    {


    }
}