/**
 * @file  arm_matrix_port.c
 * @brief CMSIS-DSP 浮点矩阵运算的最小本地实现
 *
 * 背景：
 *   本工程 Middlewares/ST/ARM/DSP 下只保留了 arm_math.h 头文件，
 *   既没有 CMSIS-DSP 源码，也没有预编译库 (libarm_cortexM7lfdp_math.a)。
 *   而 Kalman_Filter.h 通过宏把 Matrix_* 映射到 arm_mat_*_f32，
 *   于是链接期出现 undefined reference to `arm_mat_xxx_f32'。
 *
 *   此处仅实现 Kalman/EKF 实际用到的 6 个函数：
 *     arm_mat_init_f32 / add / sub / mult / trans / inverse
 *   矩阵按行主序存储，A(i,j) = pData[i * numCols + j]，与 CMSIS 约定一致。
 *
 * 注意：
 *   若后续引入官方 CMSIS-DSP 库，请删除本文件并同步删除 CMakeLists.txt
 *   中对应条目，否则会出现符号重复定义。
 */

#include "arm_math.h"
#include <math.h>
#include <stddef.h>

/* 求逆支持的最大阶数（EKF 中 S 为 3x3，留出余量） */
#define ARM_MAT_PORT_MAX_DIM 6U

/**
 * @brief 浮点矩阵结构体初始化
 */
void arm_mat_init_f32(arm_matrix_instance_f32 * S,
                      uint16_t nRows,
                      uint16_t nColumns,
                      float32_t * pData)
{
    if (S == NULL)
    {
        return;
    }
    S->numRows = nRows;
    S->numCols = nColumns;
    S->pData   = pData;
}

/* 加/减法的公共尺寸校验：A、B、Dst 三者尺寸必须一致 */
static arm_status arm_mat_port_check_same_dims(const arm_matrix_instance_f32 * pSrcA,
                                               const arm_matrix_instance_f32 * pSrcB,
                                               const arm_matrix_instance_f32 * pDst)
{
    if ((pSrcA->numRows != pSrcB->numRows) || (pSrcA->numCols != pSrcB->numCols))
    {
        return ARM_MATH_SIZE_MISMATCH;
    }
    if ((pDst->numRows != pSrcA->numRows) || (pDst->numCols != pSrcA->numCols))
    {
        return ARM_MATH_SIZE_MISMATCH;
    }
    return ARM_MATH_SUCCESS;
}

/**
 * @brief 浮点矩阵加法 Dst = A + B
 */
arm_status arm_mat_add_f32(const arm_matrix_instance_f32 * pSrcA,
                           const arm_matrix_instance_f32 * pSrcB,
                           arm_matrix_instance_f32 * pDst)
{
    uint32_t count;
    uint32_t i;
    arm_status status = arm_mat_port_check_same_dims(pSrcA, pSrcB, pDst);

    if (status != ARM_MATH_SUCCESS)
    {
        return status;
    }

    count = (uint32_t)pSrcA->numRows * (uint32_t)pSrcA->numCols;
    for (i = 0U; i < count; i++)
    {
        pDst->pData[i] = pSrcA->pData[i] + pSrcB->pData[i];
    }

    return ARM_MATH_SUCCESS;
}

/**
 * @brief 浮点矩阵减法 Dst = A - B
 */
arm_status arm_mat_sub_f32(const arm_matrix_instance_f32 * pSrcA,
                           const arm_matrix_instance_f32 * pSrcB,
                           arm_matrix_instance_f32 * pDst)
{
    uint32_t count;
    uint32_t i;
    arm_status status = arm_mat_port_check_same_dims(pSrcA, pSrcB, pDst);

    if (status != ARM_MATH_SUCCESS)
    {
        return status;
    }

    count = (uint32_t)pSrcA->numRows * (uint32_t)pSrcA->numCols;
    for (i = 0U; i < count; i++)
    {
        pDst->pData[i] = pSrcA->pData[i] - pSrcB->pData[i];
    }

    return ARM_MATH_SUCCESS;
}

/**
 * @brief 浮点矩阵乘法 Dst = A * B
 * @note  A: MxK, B: KxN, Dst: MxN
 */
arm_status arm_mat_mult_f32(const arm_matrix_instance_f32 * pSrcA,
                            const arm_matrix_instance_f32 * pSrcB,
                            arm_matrix_instance_f32 * pDst)
{
    uint16_t i, j, k;
    uint16_t m, n, ka;

    m  = pSrcA->numRows;
    ka = pSrcA->numCols;
    n  = pSrcB->numCols;

    if ((pSrcB->numRows != ka) || (pDst->numRows != m) || (pDst->numCols != n))
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    for (i = 0U; i < m; i++)
    {
        for (j = 0U; j < n; j++)
        {
            float32_t sum = 0.0f;
            for (k = 0U; k < ka; k++)
            {
                sum += pSrcA->pData[i * ka + k] * pSrcB->pData[k * n + j];
            }
            pDst->pData[i * n + j] = sum;
        }
    }

    return ARM_MATH_SUCCESS;
}

/**
 * @brief 浮点矩阵转置 Dst = A^T
 */
arm_status arm_mat_trans_f32(const arm_matrix_instance_f32 * pSrc,
                             arm_matrix_instance_f32 * pDst)
{
    uint16_t i, j;

    if ((pDst->numRows != pSrc->numCols) || (pDst->numCols != pSrc->numRows))
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    for (i = 0U; i < pSrc->numRows; i++)
    {
        for (j = 0U; j < pSrc->numCols; j++)
        {
            pDst->pData[j * pSrc->numRows + i] = pSrc->pData[i * pSrc->numCols + j];
        }
    }

    return ARM_MATH_SUCCESS;
}

/**
 * @brief 浮点方阵求逆 Dst = inv(A)，高斯-约当消元 + 部分选主元
 * @note  仅支持方阵，阶数上限 ARM_MAT_PORT_MAX_DIM。
 *        使用静态暂存区，故不可重入；本工程只有单个 EKF 实例占用。
 */
arm_status arm_mat_inverse_f32(const arm_matrix_instance_f32 * src,
                               arm_matrix_instance_f32 * dst)
{
    static float32_t aug[ARM_MAT_PORT_MAX_DIM][2U * ARM_MAT_PORT_MAX_DIM];

    uint16_t n, i, j, k;
    uint16_t cols2;
    float32_t pivot_max, tmp;

    if ((src == NULL) || (dst == NULL))
    {
        return ARM_MATH_ARGUMENT_ERROR;
    }
    if (src->numRows != src->numCols)
    {
        return ARM_MATH_SIZE_MISMATCH;
    }
    if ((dst->numRows != src->numRows) || (dst->numCols != src->numCols))
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    n = src->numRows;
    if ((n == 0U) || (n > ARM_MAT_PORT_MAX_DIM))
    {
        return ARM_MATH_SIZE_MISMATCH;
    }

    cols2 = (uint16_t)(2U * n);

    /* 构造增广矩阵 [A | I] */
    for (i = 0U; i < n; i++)
    {
        for (j = 0U; j < n; j++)
        {
            aug[i][j] = src->pData[i * n + j];
        }
        for (j = 0U; j < n; j++)
        {
            aug[i][n + j] = (i == j) ? 1.0f : 0.0f;
        }
    }

    for (i = 0U; i < n; i++)
    {
        /* 部分选主元：在当前列余下元素中挑绝对值最大者 */
        k = i;
        pivot_max = fabsf(aug[i][i]);
        for (j = (uint16_t)(i + 1U); j < n; j++)
        {
            if (fabsf(aug[j][i]) > pivot_max)
            {
                pivot_max = fabsf(aug[j][i]);
                k = j;
            }
        }

        if (pivot_max < 1.0e-12f)
        {
            return ARM_MATH_SINGULAR;
        }

        /* 交换行 */
        if (k != i)
        {
            for (j = 0U; j < cols2; j++)
            {
                tmp = aug[i][j];
                aug[i][j] = aug[k][j];
                aug[k][j] = tmp;
            }
        }

        /* 主元归一化 */
        tmp = aug[i][i];
        for (j = 0U; j < cols2; j++)
        {
            aug[i][j] /= tmp;
        }

        /* 消去同列其他行 */
        for (j = 0U; j < n; j++)
        {
            if (j == i)
            {
                continue;
            }
            tmp = aug[j][i];
            if (tmp == 0.0f)
            {
                continue;
            }
            for (k = 0U; k < cols2; k++)
            {
                aug[j][k] -= tmp * aug[i][k];
            }
        }
    }

    for (i = 0U; i < n; i++)
    {
        for (j = 0U; j < n; j++)
        {
            dst->pData[i * n + j] = aug[i][n + j];
        }
    }

    return ARM_MATH_SUCCESS;
}

/***************************** 最小本地实现结束 *****************************/
