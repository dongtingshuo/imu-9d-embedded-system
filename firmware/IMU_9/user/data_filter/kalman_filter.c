/*
 * @file kalman_filter.c
 * @brief 卡尔曼滤波器实现模块
 * @description 实现用于IMU偏航角融合的卡尔曼滤波算法
 * 
 * @details
 * - 融合陀螺仪角速度和磁力计偏航角数据
 * - 利用卡尔曼滤波器进行最优估计
 * - 自动调节传感器权重，提高角度估计精度
 * - 可扩展用于其他传感器数据融合应用
 */

#include "kalman_filter.h"
#include "imu_9.h"
#include "math.h"

// 卡尔曼滤波器状态节点（当前时刻和上一时刻）
Kalman_node kalman_this_time, kalman_last_time;

// 地磁偏角补偿变量
float a;  // 地磁偏角α，需要根据地理位置查表获得

/**
 * @brief 卡尔曼滤波器初始化函数
 * @param 无
 * @return 无
 * @note 
 * - 初始化所有卡尔曼滤波器参数
 * - 设置过程噪声和测量噪声协方差
 * - 建立初始状态估计值
 */
void kalman_init(void)
{
    // 地磁偏角初始化（需要根据实际地理位置设置）
    a = -2.5;  // 地磁偏角α，通过查表得到，查表过程从略

    // 初始化卡尔曼滤波器当前时刻参数
    kalman_this_time.k = 0;                    // 卡尔曼增益初始值
    kalman_this_time.p = 0;                    // 估计误差协方差初始值
    kalman_this_time.q = 0.0001;               // 过程噪声协方差（经验值0.0025-0.003） 
    kalman_this_time.r = 0.01f;                // 测量噪声协方差（经验值0.001）

    // 初始化卡尔曼滤波器上一时刻参数
    kalman_last_time.k = 0;                    // 卡尔曼增益初始值
    kalman_last_time.p = 1;                    // 估计误差协方差初始值（设为较大值）
    kalman_last_time.q = kalman_this_time.q;   // 继承过程噪声协方差
    kalman_last_time.r = kalman_this_time.r;   // 继承测量噪声协方差
    kalman_last_time.x = 0.0f;                 // 状态估计初始值（假定为地磁偏航角）
}

/**
 * @brief 卡尔曼滤波循环处理函数
 * @param gyro_z Z轴陀螺仪角速度数据（度/秒）
 * @param magYaw 磁力计测得的偏航角数据（度）
 * @param kalman_dt 卡尔曼滤波器采样时间间隔（秒）
 * @return 无
 * @note 
 * - 融合陀螺仪角速度和磁力计偏航角数据
 * - 实现标准卡尔曼滤波五步算法
 * - 如果将角速度来源改为车轮编码器，也可实现地磁和车轮数据融合
 */
void loop_kalman(float gyro_z, float magYaw, float kalman_dt)
{
    // 步骤1：先验预测（预测步）
    // 利用上一时刻状态和陀螺仪角速度预测当前时刻状态
    kalman_this_time.pre_x = kalman_last_time.x + gyro_z * kalman_dt;
    
    // 步骤2：预测误差协方差更新
    // 计算先验预测方差 = 上一时刻后验方差 + 过程噪声协方差
    kalman_this_time.p = kalman_last_time.p + kalman_last_time.q;
    
    // 步骤3：计算卡尔曼增益
    // K = P_prior / (P_prior + R)，决定预测值和测量值的权重分配
    kalman_this_time.k = kalman_this_time.p / (kalman_this_time.p + kalman_this_time.r);
    
    // 步骤4：状态更新（校正步）
    // 融合预测值和测量值得到最优估计
    kalman_this_time.x = kalman_this_time.pre_x + kalman_this_time.k * (magYaw - kalman_this_time.pre_x);
    
    // 步骤5：更新误差协方差
    // 更新后验估计误差协方差
    kalman_this_time.p = (1 - kalman_this_time.k) * kalman_this_time.p;
    
    // 时间节点推进：将当前时刻数据保存为下一次迭代的历史数据
    kalman_last_time = kalman_this_time;       // 整体复制结构体
    kalman_last_time.x = kalman_this_time.x;   // 保存状态估计值
    kalman_last_time.p = kalman_this_time.p;   // 保存误差协方差
    kalman_last_time.k = kalman_this_time.k;   // 保存卡尔曼增益
}
