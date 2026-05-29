/*
 * acc_gry.c
 *
 *  Description: LSM6DS3加速度计和陀螺仪驱动模块
 *               提供传感器初始化、数据采集和校准功能
 */

#include "acc_gry.h"
#include "IIC_bus.h"
#include "imu_9.h"
#include "in_flash.h"

// LSM6DS3传感器初始化寄存器配置表
reg_cfg_t acc_gyro_init_reg[20] =
{
		{ CTRL3_C, 0x01 },    // 复位传感器
		{ CTRL3_C, 0x44 },    // 块数据更新和自动增加寄存器地址
		{ CTRL1_XL, ODR_1660HZ | ACC_SCALE_2g | 0x02 },  // 加速度计：1660Hz输出频率，±2g量程
		{ CTRL8_XL, 0xa8 },   // 加速度计低通滤波配置
		{ CTRL2_G, ODR_1660HZ | GRY_SCALE_500},  // 陀螺仪：1660Hz输出频率，±500dps量程
};

/**
 * @brief  加速度计和陀螺仪初始化
 * @param  void
 * @return 传感器ID值 (正常为0x6A，失败返回其他值)
 * @note   配置LSM6DS3传感器的工作模式和参数
 */
uint8_t acc_gyro_init(void)
{
	// 存储传感器ID
	uint8_t id = 0;
	// 配置寄存器索引
	uint8_t cfg_index = 0;

	// 读取传感器WHO_AM_I寄存器，验证传感器ID
	BSP_I2C3_ReadReg(LSM6DS3_ADDR, WHO_AM_I, &id, 1);

    // 遍历初始化寄存器配置表，逐一配置传感器
    for (cfg_index=0; cfg_index<sizeof(acc_gyro_init_reg)/sizeof(reg_cfg_t); cfg_index++)
    {
    	// 跳过无效的配置项
    	if(acc_gyro_init_reg[cfg_index].reg==0&&acc_gyro_init_reg[cfg_index].dat==0)
    	{
    		continue;
    	}
    	// 写入配置寄存器
    	BSP_I2C3_WriteReg(LSM6DS3_ADDR,acc_gyro_init_reg[cfg_index].reg, &acc_gyro_init_reg[cfg_index].dat,1);
        // 延时确保寄存器写入完成
        HAL_Delay(1);

    }

	return id;  // 返回传感器ID用于验证初始化是否成功
}

/**
 * @brief  六轴数据采样
 * @param  gyro 陀螺仪数据缓冲区(3个int16_t，存储X/Y/Z轴角速度)
 * @param  acc  加速度计数据缓冲区(3个int16_t，存储X/Y/Z轴加速度)
 * @return void
 */
void acc_gyro_sample_data(int16_t *gyro,int16_t *acc )
{
	// 数据缓冲区，用于存储从传感器读取的6字节原始数据
	uint8_t r_data[6];

	// 从加速度计寄存器读取6字节数据(X/Y/Z轴各2字节)
	BSP_I2C3_ReadReg(LSM6DS3_ADDR, ACCEL_XOUT_L, r_data, 6);

	// 将读取的字节数据组合成16位有符号整数(小端模式)
	acc[0] = (int16_t)(r_data[0] + (r_data[1] << 8));  // X轴加速度
	acc[1] = (int16_t)(r_data[2] + (r_data[3] << 8));  // Y轴加速度
	acc[2] = (int16_t)(r_data[4] + (r_data[5] << 8));  // Z轴加速度

	// 从陀螺仪寄存器读取6字节数据(X/Y/Z轴各2字节)
	BSP_I2C3_ReadReg(LSM6DS3_ADDR, GYRO_XOUT_L, r_data, 6);
	// 将读取的字节数据组合成16位有符号整数(小端模式)
	gyro[0] = (int16_t)(r_data[0] + (r_data[1] << 8));  // X轴角速度
	gyro[1] = (int16_t)(r_data[2] + (r_data[3] << 8));  // Y轴角速度
	gyro[2] = (int16_t)(r_data[4] + (r_data[5] << 8));  // Z轴角速度

}

/**
 * @brief  设置加速度计和陀螺仪零点偏移校准
 * @param  void
 * @return void
 * @note   通过多次采样求平均值来计算零点偏移，并保存到Flash
 */
void set_acc_gyro_offset(void)
{
    // 循环计数器
    uint8_t i;
    // 零点偏移值变量
    int16_t ax_offset, ay_offset, az_offset, gx_offset, gy_offset, gz_offset;
    // 累加和变量(使用32位防止溢出)
    int32_t ax_offset_sum, ay_offset_sum, az_offset_sum, gx_offset_sum, gy_offset_sum, gz_offset_sum;
    // 陀螺仪和加速度计零点偏移数组
    int16_t gyro_off[3],acc_off[3];

    // 初始化累加和为0
    ax_offset_sum = 0;
    ay_offset_sum = 0;
    az_offset_sum = 0;
    gx_offset_sum = 0;
    gy_offset_sum = 0;
    gz_offset_sum = 0;

    // 进行20次采样来计算平均零点偏移
    for (i = 0; i < 20; i++)
   {
	  // 采集加速度计和陀螺仪数据
	  acc_gyro_sample_data(gyro_off,acc_off);

	   // 获取加速度计当前采样值
	   ax_offset = acc_off[0];
	   ay_offset = acc_off[1];
	   az_offset = acc_off[2];
	   // 累加加速度计数据
	   ax_offset_sum = ax_offset_sum + ax_offset;
	   ay_offset_sum = ay_offset_sum + ay_offset;
	   az_offset_sum = az_offset_sum + az_offset;

	   // 获取陀螺仪当前采样值
	   gx_offset = gyro_off[0];
	   gy_offset = gyro_off[1];
	   gz_offset = gyro_off[2];
	   // 累加陀螺仪数据
	   gx_offset_sum = gx_offset_sum + gx_offset;
	   gy_offset_sum = gy_offset_sum + gy_offset;
	   gz_offset_sum = gz_offset_sum + gz_offset;
   }
    // 计算加速度计零点偏移(平均值)
    imu_9.acc_zero[0] = ax_offset_sum/20;
    imu_9.acc_zero[1] = ay_offset_sum/20;
    imu_9.acc_zero[2] = az_offset_sum/20 - 16384;  // Z轴需要减去重力加速度对应的数字量(1g = 16384 LSB)
    // 计算陀螺仪零点偏移(平均值)
    imu_9.gyro_zero[0] = gx_offset_sum/20;
    imu_9.gyro_zero[1] = gy_offset_sum/20;
    imu_9.gyro_zero[2] = gz_offset_sum/20;

    // 将校准结果存入Flash存储器，用于掉电保存
    STMFLASH_Write(ACC_ZERO_ADDR,(uint8_t*)&imu_9.acc_zero,6);   // 保存加速度计零点偏移(6字节)
    STMFLASH_Write(GYRO_ZERO_ADDR,(uint8_t*)&imu_9.gyro_zero,6); // 保存陀螺仪零点偏移(6字节)





}
