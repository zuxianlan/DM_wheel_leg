/**
  ******************************************************************************
  * @file           : MPC_matrix.c
  * @author         : gagami
  * @brief          : None
  * @attention      : None
  * @date           : 2025/8/26
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "MPC_matrix.h"
#include <string.h>
#include "arm_math.h"
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/

/* Function Declaration ------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/

// 矩阵索引计算 (行优先)
int idx(int row, int col, int cols)
{
  return row * cols + col;
}

void Matrix_Cpoy(float* Mat, float* Mat_new, int rows, int cols)
{
  for (int i = 0; i < rows; i++)
  {
    for (int j = 0; j < cols; j++)
    {
      Mat_new[idx(i, j, cols)] = Mat[idx(i, j, cols)];
    }
  }
}

/**
 * @brief 矩阵转置
 *
 * @param Mat 转置前矩阵
 * @param Mat_new 转置后矩阵
 * @param rows 矩阵行数
 * @param cols 矩阵列数
 * @return
 */
void Matrix_Transpose(float* Mat, float* Mat_new, int rows, int cols)
{
  for (int i = 0; i < rows; i++)
  {
    for (int j = 0; j < cols; j++)
    {
      Mat_new[idx(j, i, rows)] = Mat[idx(i, j, cols)];
    }
  }
}

/**
 * @brief 矩阵乘法 A*B
 *
 * @param A 矩阵A
 * @param rows_a 矩阵A行
 * @param cols_a 矩阵A列
 * @param B 矩阵B
 * @param rows_b 矩阵B行
 * @param cols_b 矩阵B列
 * @param result 结果矩阵
 * @return
 */
void Matrix_Multy(float* A, int rows_a, int cols_a,
                  float* B, int rows_b, int cols_b,
                  float* result)
{
  if (cols_a != rows_b)
  {
    memset(result, 0, rows_a * cols_b * sizeof(float));
    return;
  }

  for (int i = 0; i < rows_a; i++)
  {//取A的每一行
    for (int j = 0; j < cols_b; j++)
    {//取B的每一列
      float sum = 0;
      for (int k = 0; k < cols_a; k++)
      {//对A行的所有列，B列的所有行
        sum += A[idx(i, k, cols_a)] * B[idx(k, j, cols_b)]; //计算行列乘积之和
      }
      result[idx(i, j, cols_b)] = sum; //计算A的第i行与B的第j列乘积之和，作为result的ij元素
    }
  }
}

/**
 * @brief 矩阵求幂计算
 *
 * @param pow 计算次幂数
 * @return
 */
void Matrix_POW(float* A, int rows_a, int cols_a, int pow, float* result)
{
  float temp[rows_a * cols_a];
  Matrix_Cpoy(A, temp, rows_a, cols_a);

  if (pow == 0)
  {
    for (int i = 0; i < rows_a; i++)
    {
      for (int j = 0; j < cols_a; j++)
      {
        if (i == j)
        {
          result[idx(i, j, cols_a)] = 1.0f;
        }
        else
        {
          result[idx(i, j, cols_a)] = 0.0f;
        }
      }
    }
    return;
  }

  if (pow == 1)
  {
    Matrix_Cpoy(A, result, rows_a, cols_a);
  }

  for (int l = 1; l < pow; l++)
  {
    for (int i = 0; i < rows_a; i++)
    {
      for (int j = 0; j < cols_a; j++)
      {
        float sum = 0;
        for (int k = 0; k < cols_a; k++)
        {//对A行的所有列，B列的所有行
          sum += temp[idx(i, k, cols_a)] * A[idx(k, j, cols_a)]; //计算行列乘积之和
        }
        result[idx(i, j, cols_a)] = sum;
      }
    }
    Matrix_Cpoy(result, temp, rows_a, cols_a);
  }
}

/**
 * @brief H E矩阵计算函数
 *
 * @param
 * @return
 */
void Get_Matrix_H_E(float* M, float* C, float* Q_bar, float* R_bar, float* H, float* E, int N, int n, int p)
{
  // 公式
  // E=M'*Q_bar*C; % E: n x Np
  // H=C'*Q_bar*C+R_bar; % NP x NP

  float M_t[n * (N + 1) * n];
  memset(M_t, 0, n * (N + 1) * n * sizeof(float));

  float C_t[N*p * (N+1)*n];
  memset(C_t, 0, N*p * (N+1)*n * sizeof(float));

  float temp1[n * (N+1)*n];
  memset(temp1, 0, n * (N+1)*n * sizeof(float));

  float temp2[N*p * (N+1)*n];
  memset(temp2, 0, N*p * (N+1)*n * sizeof(float));

  Matrix_Transpose(M, M_t, (N+1)*n, n);
  Matrix_Transpose(C, C_t, (N+1)*n, N*p);

  Matrix_Multy(M_t, n, (N+1)*n,
              Q_bar, (N+1)*n, (N+1)*n,
              temp1);
  Matrix_Multy(temp1, n, (N+1)*n,
              C, (N+1)*n, N*p,
              E);

  Matrix_Multy(C_t, N*p, (N+1)*n,
              Q_bar, (N+1)*n, (N+1)*n,
              temp2);
  Matrix_Multy(temp2, N*p, (N+1)*n,
              C, (N+1)*n, N*p,
              H);

  for (int i = 0; i < N*p; i++)
  {
    for (int j = 0; j < N*p; j++)
    {
      H[idx(i, j, N*p)] += R_bar[idx(i, j, N*p)];
    }
  }

}


/**
 * @brief 得到二次规划的H矩阵和E矩阵
 *
 * @param A 状态空间方程A矩阵
 * @param B 状态空间方程B矩阵
 * @param Q 最优控制状态权重矩阵Q
 * @param R 最优控制输出权重矩阵R
 * @param F 最优控制终端误差权重矩阵F
 * @param H 二次规划矩阵H
 * @param E 二次规划矩阵E
 * @param N 预测维度
 * @param n 状态变量个数
 * @param p 控制输入个数
 * @return
 */
void MPC_build_H_E_matrix(float* A, float* B, float* Q, float* R, float* F, float* H, float* E, int N, int n, int p)
{
  // 计算中间矩阵M
  float M[(N+1)*n * n];
  memset(M, 0, (N+1)*n * n * sizeof(float));

  // 计算中间矩阵C
  float C[(N+1)*n * N*p];
  memset(C, 0, (N+1)*n * N*p * sizeof(float));

  // 维度状态权重矩阵
  float Q_bar[(N+1)*n * (N+1)*n];
  memset(Q_bar, 0, (N+1)*n * (N+1)*n * sizeof(float));

  // 维度输入权重矩阵
  float R_bar[N*p * N*p];
  memset(R_bar, 0, (N+1)*n * (N+1)*n * sizeof(float));

  // 计算临时矩阵
  float AB_result[n * p];
  memset(AB_result, 0, n * p * sizeof(float));

  // 计算临时矩阵
  float temp_a[n * n];
  memset(temp_a, 0, n * n * sizeof(float));

  for (int i = 0; i < N+1; i++)
  {
    for (int j = 0; j < n; j++)
    {
      if (i == 0)
      {
        for (int a = 0; a < n; a++)
        {
          for (int b = 0; b < n; b++)
          {
            if (a == b)
            {
              temp_a[idx(a, b, n)] = 1.0f;
            }
            else
            {
              temp_a[idx(a, b, n)] = 0.0f;
            }
          }
        }
      }
      else
      {
        Matrix_POW(A, n, n, i, temp_a);
      }
      for (int k = 0; k < n; k++)
      {
        M[idx(j + i*n, k, n)] = temp_a[idx(j, k, n)];
      }
    }
  }

  for (int i = 1; i < N+1; i++)
  {
    for (int j = 0; j < N; j++)
    {
        Matrix_POW(A, n, n, i-1-j, temp_a);
        Matrix_Multy(temp_a, n, n, B, n, p, AB_result);
      for (int k = 0; k < n; k++)
      {
        for (int l = 0; l < p; l++)
        {
          if (i > j)
          {
            C[idx(k+i*n,l+j*p, N*p)] = AB_result[idx(k, l, p)];
          }
          else
          {
            C[idx(k+i*n,l+j*p, N*p)] = 0.0f;
          }
        }
      }
    }
  }

  for (int i = 0; i < N+1; i++)
  {
    for (int j = 0; j < N+1; j++)
    {
      for (int k = 0; k < n; k++)
      {
        for (int l = 0; l < n; l++)
        {
          if (i != N)
          {
            if (l == k && i == j)
            {
              Q_bar[idx(k+i*n, l+j*n, (N+1)*n)] = Q[idx(k, l, n)];
            }
            else
            {
              Q_bar[idx(k+i*n, l+j*n, (N+1)*n)] = 0.0f;
            }
          }
          else
          {
            if (l == k && i == j)
            {
              Q_bar[idx(k+i*n, l+j*n, (N+1)*n)] = F[idx(k, l, n)];
            }
            else
            {
              Q_bar[idx(k+i*n, l+j*n, (N+1)*n)] = 0.0f;
            }
          }
        }
      }
    }
  }

  for (int i = 0; i < N; i++)
  {
    for (int j = 0; j < N; j++)
    {
      for (int k = 0; k < p; k++)
      {
        for (int l = 0; l < p; l++)
        {
          if (l == k && i == j)
          {
            R_bar[idx(k + i * p, l + j * p, N*p)] = R[idx(k, l, p)];
          }
          else
          {
            R_bar[idx(k + i * n, l + j * n, N*p)] = 0.0f;
          }
        }
      }
    }
  }

  Get_Matrix_H_E(M, C, Q_bar, R_bar, H, E, N, n, p);

}