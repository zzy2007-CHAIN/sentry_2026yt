一、变量一一对应

图片公式变量 代码变量/函数 说明
x_hat_{t-1} kf->xhat 上一次更新后的状态估计；本次更新后会被覆盖为 x_hat_t
x_hat_t^- kf->xhatminus 先验状态估计
F kf->F 状态转移矩阵，图片中也可叫 A
B kf->B 控制矩阵
u_{t-1} kf->u / kf->u_data 控制向量，来自 ControlVector
P_{t-1} kf->P 上一次后验协方差；本次更新后变成 P_t
P_t^- kf->Pminus 先验协方差
Q kf->Q 过程噪声协方差
K_t kf->K 卡尔曼增益
H kf->H 量测矩阵
H^T kf->HT 量测矩阵转置
R kf->R 量测噪声协方差
z_t kf->z / kf->z_data 量测向量，来自 MeasuredVector
S kf->S 中间量：H * P^- * H^T + R
I 隐含 代码用 P^- - K * H * P^- 实现 (I - K * H) * P^-
最终输出 kf->FilteredValue 即更新后的 xhat

二、预测公式对应

公式 1：
x_hat_t^- = F * x_hat_{t-1} + B * u_{t-1}

对应函数：Kalman_Filter_xhatMinusUpdate()

核心代码（缩进表示包含关系）：
Matrix_Multiply(&kf->F, &kf->xhat, &kf->temp_vector);
// temp_vector = F * xhat

Matrix_Multiply(&kf->B, &kf->u, &kf->temp_vector1);
// temp_vector1 = B * u

Matrix_Add(&kf->temp_vector, &kf->temp_vector1, &kf->xhatminus);
// xhatminus = F * xhat + B * u

如果没有控制量 u，就只执行：
Matrix_Multiply(&kf->F, &kf->xhat, &kf->xhatminus);
// xhatminus = F * xhat

映射关系：
xhatminus == x_hat_t^-
xhat == x_hat_{t-1}
u == u_{t-1}
F == F
B == B

公式 2：
P_t^- = F * P_{t-1} * F^T + Q

对应函数：Kalman_Filter_PminusUpdate()

核心代码：
Matrix_Transpose(&kf->F, &kf->FT);
// FT = F^T

Matrix_Multiply(&kf->F, &kf->P, &kf->Pminus);
// Pminus = F * P

Matrix_Multiply(&kf->Pminus, &kf->FT, &kf->temp_matrix);
// temp_matrix = F * P * F^T

Matrix_Add(&kf->temp_matrix, &kf->Q, &kf->Pminus);
// Pminus = F * P * F^T + Q

映射关系：
Pminus == P_t^-
P == P_{t-1}
FT == F^T
Q == Q

三、更新公式对应

公式 3：
K_t = P_t^- * H^T * (H * P_t^- * H^T + R)^-1

对应函数：Kalman_Filter_SetK()

核心代码：
Matrix_Transpose(&kf->H, &kf->HT);
// HT = H^T

Matrix_Multiply(&kf->H, &kf->Pminus, &kf->temp_matrix);
// temp_matrix = H * Pminus

Matrix_Multiply(&kf->temp_matrix, &kf->HT, &kf->temp_matrix1);
// temp_matrix1 = H * Pminus * H^T

Matrix_Add(&kf->temp_matrix1, &kf->R, &kf->S);
// S = H * Pminus * H^T + R

Matrix_Inverse(&kf->S, &kf->temp_matrix1);
// temp_matrix1 = inv(S) = (H * Pminus * H^T + R)^-1

Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->temp_matrix);
// temp_matrix = Pminus * H^T

Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);
// K = Pminus * H^T * inv(S)

映射关系：
K == K_t
Pminus == P_t^-
H == H
HT == H^T
R == R
S == H * P_t^- * H^T + R

公式 4：
x_hat_t = x_hat_t^- + K_t * (z_t - H * x_hat_t^-)

对应函数：Kalman_Filter_xhatUpdate()

核心代码：
Matrix_Multiply(&kf->H, &kf->xhatminus, &kf->temp_vector);
// temp_vector = H * xhatminus

Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1);
// temp_vector1 = z - H * xhatminus

Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector);
// temp_vector = K * (z - H * xhatminus)

Matrix_Add(&kf->xhatminus, &kf->temp_vector, &kf->xhat);
// xhat = xhatminus + K * (z - H * xhatminus)

映射关系：
xhat == x_hat_t
xhatminus == x_hat_t^-
K == K_t
z == z_t
H == H

公式 5：
P_t = (I - K_t * H) * P_t^-

代码里等价写成：
P_t = P_t^- - K_t * H * P_t^-

对应函数：Kalman_Filter_P_Update()

核心代码：
Matrix_Multiply(&kf->K, &kf->H, &kf->temp_matrix);
// temp_matrix = K * H

Matrix_Multiply(&kf->temp_matrix, &kf->Pminus, &kf->temp_matrix1);
// temp_matrix1 = K * H * Pminus

Matrix_Subtract(&kf->Pminus, &kf->temp_matrix1, &kf->P);
// P = Pminus - K * H * Pminus

映射关系：
P == P_t
Pminus == P_t^-
K == K_t
H == H

注：Pminus - KHPminus 就是 (I - KH)Pminus，与图片公式一致。

四、主流程对应

Kalman_Filter_Update() 是总入口：

Kalman_Filter_Measure(kf);
// 0. 获取量测 z 和控制 u

Kalman_Filter_xhatMinusUpdate(kf);
// 1. 预测状态：xhatminus = Fxhat + Bu

Kalman_Filter_PminusUpdate(kf);
// 2. 预测协方差：Pminus = FPFT + Q

if (kf->MeasurementValidNum != 0 || kf->UseAutoAdjustment == 0)
{
Kalman_Filter_SetK(kf);
// 3. 计算增益 K

Kalman_Filter_xhatUpdate(kf);
// 4. 状态更新 xhat

Kalman_Filter_P_Update(kf);
// 5. 协方差更新 P
}
else
{
// 无有效量测，只预测：
memcpy(kf->xhat_data, kf->xhatminus_data, ...);
memcpy(kf->P_data, kf->Pminus_data, ...);
}

也就是说，图片中的五个公式分别对应：

图片公式 代码函数
x_hat_t^- = F * x_hat_{t-1} + B * u_{t-1} Kalman_Filter_xhatMinusUpdate()
P_t^- = F * P_{t-1} * F^T + Q Kalman_Filter_PminusUpdate()
K_t = P_t^- * H^T * (H * P_t^- * H^T + R)^-1 Kalman_Filter_SetK()
x_hat_t = x_hat_t^- + K_t * (z_t - H * x_hat_t^-) Kalman_Filter_xhatUpdate()
P_t = (I - K_t * H) * P_t^- Kalman_Filter_P_Update()

五、动态调整 H R K 的部分

Kalman_Filter_Measure() 里：

if (kf->UseAutoAdjustment != 0)
H_K_R_Adjustment(kf);
else
{
memcpy(kf->z_data, kf->MeasuredVector, ...);
memset(kf->MeasuredVector, 0, ...);
}
memcpy(kf->u_data, kf->ControlVector, ...);

H_K_R_Adjustment() 做的是：

把 MeasuredVector 拷贝到 z_data，然后清零 MeasuredVector；

判断 z_data[i] != 0 是否有效；

根据 MeasurementMap 和 MeasurementDegree 重构 H；

根据 MatR_DiagonalElements 重构 R；

调整 H/HT/R/K/z 的维数，使有效量测数变成 MeasurementValidNum。

这部分不改变卡尔曼滤波五式本身，只是让 H、R、K、z 的维数能随有效传感器数量动态变化。例如气压高度、GPS 高度、加速度计只在各自更新时才有效，就通过这种方式把无效量测剔除。

六.总结

图片里的 x_hat_t^- 就是代码里的 xhatminus，
x_hat_t 就是 xhat，
P_t^- 就是 Pminus，
P_t 就是 P，
A 就是 F。

五个公式分别落在 Kalman_Filter_xhatMinusUpdate、Kalman_Filter_PminusUpdate、Kalman_Filter_SetK、Kalman_Filter_xhatUpdate、Kalman_Filter_P_Update 这五个函数里。