/*
 * @file attitude_algorithm.c
 * @brief 姿态算法实现模块
 * @description 实现基于互补滤波的姿态解算算法，融合陀螺仪和加速度计数据
 * 
 * @details
 * - 使用互补滤波算法融合传感器数据
 * - 支持俯仰角、横滚角计算
 * - 为IMU系统提供实时姿态估计
 */

#include "math.h"
#include "attitude_algorithm.h"
#include "imu_9.h"
#include "stdio.h"
#include "data_filter.h"
#include "debug.h"

// 互补滤波参数定义
#define ALPHA 0.98                     // 陀螺仪权重系数（高频成分）
#define BETA 0.02                      // 加速度计权重系数（低频成分）

// 卡尔曼滤波参数（备用）
#define Q_angle 0.001                  // 角度过程噪声协方差
#define Q_gyro 0.003                   // 陀螺仪过程噪声协方差
#define Q_mag 0.01                     // 磁力计过程噪声协方差
#define R_angle 0.03                   // 角度测量噪声协方差

// 数学常数定义
#define RAD_TO_DEG 57.2957795131f      // 弧度转角度系数
#define DT  0.001f                     // 采样时间间隔（1ms）

/*
 * 姿态角定义说明：
 * 
 * 偏航角（Yaw）：
 * - 绕Z轴旋转，向右转动为正（逆时针方向为正）
 * 
 * 俯仰角（Pitch）：
 * - 绕X轴旋转，抬头为正（Y轴正方向为前）
 * 
 * 横滚角（Roll）：
 * - 绕Y轴旋转，向右转动为正（X轴正方向为右）
 */


// 姿态角输出结构体全局变量
Out_Euler out_euler;

/**
 * @brief 互补滤波姿态解算函数
 * @param gyr 陀螺仪三轴角速度数据
 * @param acc 加速度计三轴加速度数据
 * @return 计算得到的欧拉角（俯仰角和横滚角）
 * @note 
 * - 使用互补滤波算法融合陀螺仪和加速度计数据
 * - 陀螺仪提供高频动态响应，加速度计提供低频静态基准
 * - 当前版本不包含偏航角计算（需要磁力计数据）
 */
Out_Euler complementaryFilter(AXIS gyr, AXIS acc)
{
	Out_Euler euler;                   // 输出的欧拉角结构体

	// 静态变量保存上一次的姿态角度值
	static float roll = 0.0f;          // 横滚角历史值
	static float pitch = 0.0f;         // 俯仰角历史值
	static float yaw = 0.0f;           // 偏航角历史值（暂未使用）

    // 通过加速度计数据计算当前瞬时姿态角
    // 横滚角：利用Y轴和Z轴加速度分量计算
	float accelRoll = atan2(acc.y, acc.z) * RAD_TO_DEG;
	// 俯仰角：利用X轴加速度和Y、Z轴合成加速度计算
	float accelPitch = atan2(-acc.x, sqrt(acc.y * acc.y + acc.z * acc.z)) * RAD_TO_DEG;
	// float accelYaw = 0.0;  // 加速度计无法直接测量偏航角，需要磁力计

    // 提取陀螺仪角速度数据（单位：度/秒）
	float gyroRollRate = gyr.x;        // X轴角速度（横滚角速度）
	float gyroPitchRate = gyr.y;       // Y轴角速度（俯仰角速度）
	float gyroYawRate = gyr.z;         // Z轴角速度（偏航角速度）
	
    // 互补滤波器核心算法：融合陀螺仪积分和加速度计测量值
    // 公式：angle = α × (上次角度 + 陀螺仪积分) + (1-α) × 加速度计测量值
    roll = ALPHA * (roll + gyroRollRate * DT) + (1 - ALPHA) * accelRoll;
    pitch = ALPHA * (pitch + gyroPitchRate * DT) + (1 - ALPHA) * accelPitch;

    // 将计算结果保存到输出结构体
    euler.pitch = pitch;               // 俯仰角赋值
    euler.roll = roll;                 // 横滚角赋值

    return euler;                      // 返回计算得到的姿态角
}

/**
 * @brief 获取互补滤波姿态角主函数
 * @param 无
 * @return 无
 * @note 
 * - 从IMU数据结构中读取传感器数据
 * - 调用互补滤波算法计算姿态角
 * - 将结果保存到全局输出变量中
 * - 可选择输出到调试接口
 */
void complementary_get_euler(void)
{
	AXIS gyr, acc;                     // 陀螺仪和加速度计数据结构体

	// 从IMU全局数据结构中读取陀螺仪数据（单位：度/秒）
	gyr.x = imu_9.f_gyro[0];          // X轴角速度
	gyr.y = imu_9.f_gyro[1];          // Y轴角速度
	gyr.z = imu_9.f_gyro[2];          // Z轴角速度

	// 从IMU全局数据结构中读取加速度计数据（单位：g）
	acc.x = imu_9.f_acc[0];           // X轴加速度
	acc.y = imu_9.f_acc[1];           // Y轴加速度
	acc.z = imu_9.f_acc[2];           // Z轴加速度

	// 调用互补滤波算法计算姿态角
	out_euler = complementaryFilter(gyr, acc);
	
	// 可选的调试输出（当前注释掉）
	// 通过USB输出姿态角数据到VOFA+上位机进行可视化
	// vofa_JustFloat_USB_output(out_euler.roll, out_euler.pitch, out_euler.yaw, 0);
}


