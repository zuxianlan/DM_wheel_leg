/**
  ******************************************************************************
  * @file           : MPC_matrix.h
  * @author         : gagami
  * @brief          : None
  * @attention      : None
  * @date           : 2025/8/26
  ******************************************************************************
  */

#ifndef MPC_MATRIX_H
#define MPC_MATRIX_H

/* Includes ------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/

/* Function Declaration ------------------------------------------------------*/
#ifdef __cplusplus
extern "C" {
#endif

  void MPC_build_H_E_matrix(float* A, float* B, float* Q, float* R, float* F, float* H, float* E, int N, int n, int p);
  void Matrix_Multy(float* A, int rows_a, int cols_a,
                    float* B, int rows_b, int cols_b,
                    float* result);

#ifdef __cplusplus
}
#endif


#endif //MPC_MATRIX_H
