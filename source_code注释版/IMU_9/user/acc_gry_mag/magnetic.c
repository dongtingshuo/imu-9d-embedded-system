/*
 * magnetic.c
 *  
 *  Description: LIS2MDL磁力计驱动模块
 *               提供磁力计初始化、数据采集、校准和椭球校正功能
 */

#include "magnetic.h"
#include "IIC_bus.h"
#include "imu_9.h"
#include "in_flash.h"

// LIS2MDL磁力计初始化寄存器配置表
reg_cfg_t mag_init_reg[10] =
{
		{LIS2MDL_CFG_REG_A,LIS2MDL_CFGA_TEMP_EN | LIS2MDL_CFGA_ODR_100HZ | LIS2MDL_CFGA_MODE_CONTINUE},/* 启用温度补偿,100Hz输出频率,连续测量模式 */
		{LIS2MDL_CFG_REG_B,LIS2MDL_CFGB_OFF_CANC_EN | LIS2MDL_CFGB_LPF_EN},/* 启用偏移补偿和低通滤波 */
		{LIS2MDL_CFG_REG_C,LIS2MDL_CFGC_BDU}, /* 开启块数据更新保护 */

};

/**
 * @brief  读取磁力计零点偏移数据
 * @param  mag_offset 磁力计零点偏移缓冲区(3个int16_t，存储X/Y/Z轴偏移值)
 * @return void
 * @note   从磁力计内部偏移寄存器读取硬件偏移补偿值
 */
void mag_sample_offset_data(int16_t *mag_offset ) //读零点
{
	// 数据缓冲区，用于存储从磁力计偏移寄存器读取的6字节数据
	uint8_t r_data[6];

	// 从磁力计偏移寄存器读取6字节数据(X/Y/Z轴各2字节)
	BSP_I2C1_ReadReg(LIS2MDL_I2C_ADD, LIS2MDL_OFFSET_X_REG_L, r_data, 6);

	// 将读取的字节数据组合成16位有符号整数(小端模式)
	mag_offset[0] = (int16_t)(r_data[0] + (r_data[1] << 8));  // X轴偏移
	mag_offset[1] = (int16_t)(r_data[2] + (r_data[3] << 8));  // Y轴偏移
	mag_offset[2] = (int16_t)(r_data[4] + (r_data[5] << 8));  // Z轴偏移

}

/**
 * @brief  写入磁力计零点偏移数据
 * @param  x_offset X轴偏移值
 * @param  y_offset Y轴偏移值  
 * @param  z_offset Z轴偏移值
 * @return void
 * @note   将偏移值写入磁力计内部偏移寄存器进行硬件补偿
 */
void mag_Write_Offset(int16_t x_offset,int16_t y_offset,int16_t z_offset)  //写零点
{
	// 写入缓冲区
	uint8_t w_buf[6];

	// 将16位偏移值拆分为低字节和高字节
	w_buf[0] =  x_offset & 0xFF;        // X轴偏移低字节
	w_buf[1] = (x_offset >> 8) & 0xFF;  // X轴偏移高字节
	w_buf[2] =  y_offset & 0xFF;        // Y轴偏移低字节
	w_buf[3] = (y_offset >> 8) & 0xFF;  // Y轴偏移高字节
	w_buf[4] =  z_offset & 0xFF;        // Z轴偏移低字节
	w_buf[5] = (z_offset >> 8) & 0xFF;  // Z轴偏移高字节

	// 将偏移数据写入磁力计偏移寄存器
	BSP_I2C1_WriteReg(LIS2MDL_I2C_ADD,LIS2MDL_OFFSET_X_REG_L, w_buf,6);
}

/**
 * @brief  软件延时函数
 * @param  ms 延时毫秒数
 * @return void
 * @note   基于NOP指令的简单延时，用于磁力计操作间的等待
 */
void software_Delay(uint32_t ms)
{
    // 根据系统时钟估算的延时循环次数
    uint32_t Delay = ms * 20;
    do
    {
        __NOP();  // 空操作指令
    }
    while (Delay --);
}

/**
 * @brief  等待磁力计数据更新
 * @param  void
 * @return void
 * @note   轮询状态寄存器直到数据就绪标志置位
 */
static void mag_wait_data_update(void)
{
	// 状态寄存器值
	uint8_t sta = 0;
	// 轮询状态寄存器，等待数据就绪(bit3=1)
	while((sta & 0x08)==0)
	{
		// 读取状态寄存器
		BSP_I2C1_ReadReg(LIS2MDL_I2C_ADD,LIS2MDL_STATUS_REG,&sta,1);
		// 短暂延时
		software_Delay(2);
	}
}

/**
 * @brief  采集磁力计数据 * @param  mag 磁力计数据缓冲区(3个int16_t，存储X/Y/Z轴磁场强度)
 * @return void
 * @note   从磁力计输出寄存器读取三轴磁场数据
 */
void mag_sample_data(int16_t *mag )
{
	// 数据缓冲区，用于存储从磁力计读取的6字节原始数据
	uint8_t r_data[6];
//	mag_wait_data_update();  // 可选：等待数据更新
	// 从磁力计输出寄存器读取6字节数据(X/Y/Z轴各2字节)
	BSP_I2C1_ReadReg(LIS2MDL_I2C_ADD, LIS2MDL_OUTX_L_REG, r_data, 6);  //读地磁原始数据
    // 将读取的字节数据组合成16位有符号整数(小端模式)
    mag[0] = (int16_t)(r_data[0] + (r_data[1] << 8));  // X轴磁场
	mag[1] = (int16_t)(r_data[2] + (r_data[3] << 8));  // Y轴磁场
	mag[2] = (int16_t)(r_data[4] + (r_data[5] << 8));  // Z轴磁场

}

/**
 * @brief  磁力计初始化
 * @param  void
 * @return 传感器ID值 (正常为0x40，失败返回其他值)
 * @note   配置LIS2MDL磁力计的工作模式和参数，并进行硬铁校正
 */
uint8_t mag_init(void)
{
	// 存储传感器ID
	uint8_t id = 0;
	// 配置寄存器索引
	uint8_t cfg_index = 0;
	// 寄存器读取缓冲区
	uint8_t read_reg_data[3];
	// 硬铁偏移校正值
	int16_t mag_hard_iron[3];

	// 读取磁力计WHO_AM_I寄存器，验证传感器ID
	BSP_I2C1_ReadReg(LIS2MDL_I2C_ADD, LIS2MDL_WHO_AM_I, &id, 1);//

    // 遍历初始化寄存器配置表，逐一配置磁力计
    for (cfg_index=0; cfg_index<sizeof(mag_init_reg)/sizeof(reg_cfg_t); cfg_index++) //写配置寄存器
    {
    	// 跳过无效的配置项
    	if(mag_init_reg[cfg_index].reg==0&&mag_init_reg[cfg_index].dat==0)
    	{
    		continue;
    	}
    	// 写入配置寄存器
    	BSP_I2C1_WriteReg(LIS2MDL_I2C_ADD,mag_init_reg[cfg_index].reg, &mag_init_reg[cfg_index].dat,1);
        // 延时确保寄存器写入完成
        HAL_Delay(1);
    }
      BSP_I2C1_ReadReg(LIS2MDL_I2C_ADD,LIS2MDL_CFG_REG_A,read_reg_data,3);/* 回读寄存器校验 */
      HAL_Delay(20);

//      mag_sample_data(mag_hard_iron);

//      mag_Write_Offset(mag_hard_iron[0],mag_hard_iron[1],mag_hard_iron[2]);

	return id;
}


int16_t mag_x_max=0,mag_x_min=0;
int16_t mag_y_max=0,mag_y_min=0;
int16_t mag_z_max=0,mag_z_min=0;



/*校准过程
 * 一段时间内连续采集地磁xyz三个轴向上的最大值和最小值，做运算
 *
 */
void mag_set_offset(void)
{

	uint32_t cnt = 0;
	uint8_t r_data[6];
	int16_t mag_off[3];
	int16_t Xoffset,Yoffset,Zoffset;

	static float Xsf;
	static float Ysf;

    int16_t xsf_buf,ysf_buf;

	while(cnt<MAG_OFFSET_TIMES)
	{
		cnt++;
		BSP_I2C1_ReadReg(LIS2MDL_I2C_ADD, LIS2MDL_OUTX_L_REG, r_data, 6);  //读地磁原始数据
		mag_off[0] = (int16_t)(r_data[0] + (r_data[1] << 8));
		mag_off[1] = (int16_t)(r_data[2] + (r_data[3] << 8));
		mag_off[2] = (int16_t)(r_data[4] + (r_data[5] << 8));

        if(mag_off[0]<mag_x_min)
        	mag_x_min = mag_off[0];
        else if(mag_off[0]>mag_x_max)
        	mag_x_max = mag_off[0];


        if(mag_off[1]<mag_y_min)
        	mag_y_min = mag_off[1];
        else if(mag_off[1]>mag_y_max)
        	mag_y_max = mag_off[1];

            if(mag_off[2]<mag_z_min)
            	mag_z_min = mag_off[2];
        else if(mag_off[2]>mag_z_max)
        	mag_z_max = mag_off[2];

        HAL_Delay(1);
	}
	cnt = 0;

    Xsf = (mag_y_max - mag_y_min) / (mag_x_max - mag_x_min);
    Ysf = (mag_x_max - mag_x_min) / (mag_y_max - mag_y_min);

    if (Xsf < 1)
    {
    	Xsf = 1;
    }

    if (Ysf < 1)
    {
    	Ysf = 1;
    }

    Xoffset = ( (mag_x_max - mag_x_min)/2 - mag_x_max) *Xsf;
    Yoffset = ( (mag_y_max - mag_y_min)/2 - mag_y_max) *Ysf;
//    Zoffset = ( (mag_z_max-mag_z_min)/2 - mag_z_max) *Xsf;

    imu_9.mag_xsf = Xsf;
    imu_9.mag_ysf = Ysf;

    imu_9.mag_zero[0] = Xoffset;
    imu_9.mag_zero[1] = Yoffset;
//    imu_9.mag_zero[2] = Zoffset;
    imu_9.mag_zero[2] = 0.0f;

    xsf_buf =(uint16_t) (Xsf*1000);
    ysf_buf =(uint16_t) (Ysf*1000);

	    //存入
	STMFLASH_Write(MAG_ZERO_ADDR,(uint8_t*)&imu_9.mag_zero,6);
	STMFLASH_Write(MAG_OFFSET_XSF_ADDR,(uint8_t*)&xsf_buf,2);
	STMFLASH_Write(MAG_OFFSET_YSF_ADDR,(uint8_t*)&ysf_buf,2);

}

