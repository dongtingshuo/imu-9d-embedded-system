/*
 * imu_9.c
 *
 * 
 * 
 *  Description: 九轴IMU传感器数据采集和处理模块
 *               负责加速度计、陀螺仪、磁力计的数据获取、滤波和姿态解算
 */

#include "imu_9.h"
#include "stdio.h"
#include "data_filter.h"
#include "debug.h"
#include "attitude_algorithm.h"
#include "in_flash.h"
#include "attitude.h"



extern TIM_HandleTypeDef htim2;

// IMU数据结构体实例
imu_t imu_9;

// 加速度计滑动窗口滤波缓存
int16_t window_ax[WIN_NUM];
int16_t window_ay[WIN_NUM];
int16_t window_az[WIN_NUM];

// 陀螺仪滑动窗口滤波缓存
int16_t window_gx[WIN_NUM];
int16_t window_gy[WIN_NUM];
int16_t window_gz[WIN_NUM];

// 磁力计滑动窗口滤波缓存
int16_t window_mx[WIN_NUM];
int16_t window_my[WIN_NUM];
int16_t window_mz[WIN_NUM];

/**
 * @brief 从Flash中读取校准数据
 * @note  包括加速度计零点、陀螺仪零点、磁力计零点和磁力计椭球校正系数
 */
void read_flash_information(void)
{
	// 定义临时变量用于读取Flash中的校准系数
	int16_t xsf_read_buf,ysf_read_buf;
	// 磁力计X轴校正系数，默认值1.0
	float Xsf_temp = 1.0f;
	// 磁力计Y轴校正系数，默认值1.0
	float Ysf_temp = 1.0f;

	// 读取加速度计零点校准值
	STMFLASH_Read(ACC_ZERO_ADDR,(uint8_t*)&imu_9.acc_zero,6);
	// 读取陀螺仪零点校准值
	STMFLASH_Read(GYRO_ZERO_ADDR,(uint8_t*)&imu_9.gyro_zero,6);
	// 读取磁力计零点校准值
	STMFLASH_Read(MAG_ZERO_ADDR,(uint8_t*)&imu_9.mag_zero,6);
	// 读取磁力计X轴椭球校正系数
	STMFLASH_Read(MAG_OFFSET_XSF_ADDR,(uint8_t*)&xsf_read_buf,2);
	// 读取磁力计Y轴椭球校正系数
	STMFLASH_Read(MAG_OFFSET_YSF_ADDR,(uint8_t*)&ysf_read_buf,2);

    // 检查加速度计零点是否有效，如果为-1则设为默认值0
    if(imu_9.acc_zero[0]==-1) //默认0点是0
    {
    	imu_9.acc_zero[0] = 0;
    }
    if(imu_9.acc_zero[1]==-1)
    {
    	imu_9.acc_zero[1] = 0;
    }
    if(imu_9.acc_zero[2]==-1)
    {
    	imu_9.acc_zero[2] = 0;
    }

    // 检查陀螺仪零点是否有效，如果为-1则设为默认值0
    if(imu_9.gyro_zero[0]==-1)
    {
    	imu_9.gyro_zero[0] = 0;
    }
    // 检查陀螺仪Y轴零点是否有效
    if(imu_9.gyro_zero[1]==-1)
    {
    	imu_9.gyro_zero[1] = 0;
    }
    // 检查陀螺仪Z轴零点是否有效
    if(imu_9.gyro_zero[2]==-1)
    {
    	imu_9.gyro_zero[2] = 0;
    }

    // 检查磁力计零点是否有效，如果为-1则设为默认值0
    if(imu_9.mag_zero[0]==-1)
    {
    	imu_9.mag_zero[0] = 0;
    }
    if(imu_9.mag_zero[1]==-1)
    {
    	imu_9.mag_zero[1] = 0;
    }
    if(imu_9.mag_zero[2]==-1)
    {
    	imu_9.mag_zero[2] = 0;
    }

    Xsf_temp = xsf_read_buf;
    Ysf_temp = ysf_read_buf;

    // 检查磁力计X轴椭球校正系数是否有效，如果为-1则设为默认值1000.0f
    if(xsf_read_buf==-1)
    {
    	Xsf_temp = 1000.0f;
    }
    // 检查磁力计Y轴椭球校正系数是否有效，如果为-1则设为默认值1000.0f
    if(ysf_read_buf==-1)
    {
    	Ysf_temp = 1000.0f;
    }

    // 将椭球校正系数转换为浮点数格式（除以1000进行归一化）
    imu_9.mag_xsf = Xsf_temp/1000.0f; // 磁力计X轴椭球校正系数
   	imu_9.mag_ysf = Ysf_temp/1000.0f; // 磁力计Y轴椭球校正系数

    // 读取数据输出模式
    STMFLASH_Read(OUTPUT_ADDR,(uint8_t*)&imu_9.output_mode,1); 
    if(imu_9.output_mode==0xFF)
    {
    	imu_9.output_mode = 0; //默认欧拉角输出
    }

}


/**
 * @brief IMU初始化函数
 * @note  初始化加速度计、陀螺仪、磁力计，读取校准参数，启动定时器
 */
void imu_init(void)
{
	// 加速度计和陀螺仪初始化结果标志
	uint8_t test_id_ag = 0;
	// 磁力计初始化结果标志
	uint8_t test_id_mag = 0;

	// 初始化加速度计和陀螺仪
	test_id_ag = acc_gyro_init();
	// 初始化磁力计
    test_id_mag = mag_init();
    (void)test_id_ag;
    (void)test_id_mag;

    // 从Flash读取校准参数
    read_flash_information();
    // 初始化姿态解算模块
    init_attitude(&attitude);
    // 设置输出频率
    imu_9.output_freq = 1;
    HAL_Delay(100);
    // 启动定时器中断，开始数据采集
    HAL_TIM_Base_Start_IT(&htim2);
}

/**
 * @brief 采集IMU原始数据
 * @note  分别从加速度计、陀螺仪、磁力计读取原始数据
 */
void imu_sample_data(void)
{
	// 采集加速度计和陀螺仪数据
	acc_gyro_sample_data(imu_9.i_gyro,imu_9.i_acc);
	// 采集磁力计数据
	mag_sample_data(imu_9.i_mag);

//    usb_printf("gyro_x=%d , gyro_y=%d,gyro_z=%d\r\n",imu_9.i_gyro[0],imu_9.i_gyro[1],imu_9.i_gyro[2]);
//    usb_printf("acc_x=%d , acc_y=%d,acc_z=%d\r\n",imu_9.i_acc[0],imu_9.i_acc[1],imu_9.i_acc[2]);
//    usb_printf("mag_x=%d , mag_y=%d,mag_z=%d\r\n",imu_9.i_mag[0],imu_9.i_mag[1],imu_9.i_mag[2]);
//	usb_printf("\r\n");
}

/**
 * @brief 将九轴数据转换为实际物理数据
 * @param ax,ay,az 加速度计原始数据
 * @param gx,gy,gz 陀螺仪原始数据  
 * @param mx,my,mz 磁力计原始数据
 * @note  进行零点校正、量程转换和单位换算
 */
void imu_data_transition(int16_t ax,int16_t ay,int16_t az,int16_t gx,int16_t gy,int16_t gz,int16_t mx,int16_t my,int16_t mz)
{
	// 加速度量程为:±2G，转换为物理单位g(m/s^2)
	imu_9.f_acc[0] = (float)(ax-imu_9.acc_zero[0])/ 16393.0f;
	imu_9.f_acc[1] = (float)(ay-imu_9.acc_zero[1]) / 16393.0f;
	imu_9.f_acc[2] = (float)(az-imu_9.acc_zero[2]) / 16393.0f;

	// 陀螺仪量程为:±500dps，转换为物理单位°/s
	imu_9.f_gyro[0] = (float)(gx-imu_9.gyro_zero[0]) / 57.1f;
	imu_9.f_gyro[1] = (float)(gy-imu_9.gyro_zero[1]) / 57.1f;
	imu_9.f_gyro[2] = (float)(gz-imu_9.gyro_zero[2]) / 57.1f;

	// 磁力计数据处理，包含椭球校正和零点校正
	imu_9.f_mag[0] = (float)(imu_9.mag_xsf*mx+imu_9.mag_zero[0]) * 1.5f;
	imu_9.f_mag[1] = (float)(imu_9.mag_ysf*my+imu_9.mag_zero[1]) * 1.5f;
	imu_9.f_mag[2] = (float)(mz+imu_9.mag_zero[2]) * 1.5f;

}

/**
 * @brief 获取IMU最终处理后的数据
 * @note  包含数据采集、滤波处理和物理量转换的完整流程
 */
void imu_final_data_get(void)
{
	int16_t filter_ax ,filter_ay,filter_az ;
	int16_t filter_gx ,filter_gy,filter_gz ;
	int16_t filter_mx ,filter_my,filter_mz ;

	// 采样得到九轴原始数据
	imu_sample_data();
	
	// 对加速度计原始数据进行窗口滤波
	filter_ax = window_filter(imu_9.i_acc[0],window_ax,WIN_NUM);
	filter_ay = window_filter(imu_9.i_acc[1],window_ay,WIN_NUM);
	filter_az = window_filter(imu_9.i_acc[2],window_az,WIN_NUM);

	// 对陀螺仪原始数据进行窗口滤波
	filter_gx = window_filter(imu_9.i_gyro[0],window_gx,WIN_NUM);
	filter_gy = window_filter(imu_9.i_gyro[1],window_gy,WIN_NUM);
	filter_gz = window_filter(imu_9.i_gyro[2],window_gz,WIN_NUM);

	// 对磁力计原始数据进行窗口滤波
	filter_mx = window_filter(imu_9.i_mag[0],window_mx,WIN_NUM);
	filter_my = window_filter(imu_9.i_mag[1],window_my,WIN_NUM);
	filter_mz = window_filter(imu_9.i_mag[2],window_mz,WIN_NUM);

	// 将滤波后的原始数据转换为物理单位
	imu_data_transition(filter_ax,filter_ay,filter_az,filter_gx,filter_gy,filter_gz,filter_mx,filter_my,filter_mz);

}

/**
 * @brief 处理IMU Shell命令
 * @note  处理来自命令行的校准和输出命令
 */
void imu_9_shell_cmd_to_do(void)
{
	// 检查是否有新的Shell命令需要处理
	if(imu_9.shell_cmd_ok==1)
	{
		// 清除命令标志
		imu_9.shell_cmd_ok = 0;
	    // 处理校准命令
	    if(imu_9.cali_flag!=0)  //校准
	    {
	    	// 加速度计和陀螺仪校准
	    	if(imu_9.cali_flag==1)
	    	{
	    		set_acc_gyro_offset();  // 执行加速度计和陀螺仪零点校准
	    		imu_9.cali_flag = 0;    // 清除校准标志
	    	}
	    	// 磁力计校准
	    	else if(imu_9.cali_flag==2)
	    	{
	    		mag_set_offset();       // 执行磁力计零点校准
	    		imu_9.cali_flag = 0;    // 清除校准标志
	    	}
	    }
	    // 处理数据输出命令
	    if(imu_9.output_flag!=0)  //数据输出
	    {
	    	// 保存新的输出模式到Flash
	    	STMFLASH_Write(OUTPUT_ADDR,&imu_9.output_mode,1);
	    	imu_9.output_flag = 0;  // 清除输出标志
	    }

	}

}

/**
 * @brief 数据输出模式选择函数
 * @param mode 输出模式选择(0-6)
 * @note  支持多种数据输出格式，用于VOFA+等上位机显示
 */
void data_output_mode(uint8_t mode)  //数据输出模式,vofa+查看曲线图形
{
	switch(mode)
	{
	case 0:  //欧拉角输出 - 输出横滚角、俯仰角、偏航角
		vofa_FireWater_USB_output(attitude.data.rol, attitude.data.pitch, attitude.data.yaw,imu_9.mag_yaw_test);
//		vofa_FireWater_output(attitude.data.rol, attitude.data.pitch, attitude.data.yaw);
		break;
	case 1: //四元数输出 - 输出四元数q0,q1,q2,q3
		vofa_FireWater_USB_output(attitude.process.quaternion[0],attitude.process.quaternion[1],attitude.process.quaternion[2],attitude.process.quaternion[3]);

		break;
	case 2://线性加速度输出 - 输出去除重力加速度的线性加速度
		vofa_FireWater_USB_output(attitude.data.acc_correct.x,attitude.data.acc_correct.y,attitude.data.acc_correct.z-1000.0f,2.0f);
		break;
	case 3://加速度数据输出 - 单位：g(m/s^2)
		vofa_FireWater_USB_output(imu_9.f_acc[0],imu_9.f_acc[1],imu_9.f_acc[2],3.0f);
		break;
	case 4://陀螺仪数据输出 - 单位为：°/s
		vofa_FireWater_USB_output(imu_9.f_gyro[0],imu_9.f_gyro[1],imu_9.f_gyro[2],4.0f);
		break;
	case 5://磁力计数据输出 - 单位：mGauss
		vofa_FireWater_USB_output(imu_9.f_mag[0],imu_9.f_mag[1],imu_9.f_mag[2],5.0f);
		break;
	case 6://九轴数据CSV格式输出 - 用于数据记录和分析
		usb_printf("simples:%f,%f,%f,%f,%f,%f,%f,%f,%f\n",imu_9.f_acc[0],imu_9.f_acc[1],imu_9.f_acc[2],imu_9.f_gyro[0],imu_9.f_gyro[1],imu_9.f_gyro[2],imu_9.f_mag[0],imu_9.f_mag[1],imu_9.f_mag[2]);
//		usb_printf("%f,%f,%f,%f,%f,%f,%f,%f,%f\n",imu_9.f_acc[0],imu_9.f_acc[1],imu_9.f_acc[2],imu_9.f_gyro[0],imu_9.f_gyro[1],imu_9.f_gyro[2],imu_9.f_mag[0],imu_9.f_mag[1],imu_9.f_mag[2]);

		break;
	default:
		// 默认情况不输出任何数据
		break;
	}

}

/**
 * @brief 定时器中断回调函数
 * @param htim 定时器句柄
 * @note  在定时器中断中执行IMU数据采集和姿态解算
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	// 定时器计数器，用于控制数据输出频率
	static uint16_t TimerCount = 0;
	// 磁力计偏航角测试变量
	// 检查是否为定时器2中断
	if (htim == (&htim2))  //
	{
		TimerCount++;  // 定时器计数器递增
		// 检查是否到达输出频率间隔 (1ms采集一次传感器数据，1KHz频率)
		if(TimerCount >= imu_9.output_freq)  //1ms采集一次传感器数据  1KHz
		{
			// 只有在非校准状态下才进行数据采集和输出
			if(imu_9.cali_flag==0) //校准时不采集输出
			{
				// 切换测试引脚状态，用于示波器测量采样时间准确性
				HAL_GPIO_TogglePin(TEST_GPIO_Port, TEST_Pin); //测试引脚PA7，可使用示波器测量，确定采样时间是否准确
				// 获取IMU最终处理后的数据（包含采样、滤波、转换）
				imu_final_data_get(); //原始数据采样
				// 执行姿态解算算法，更新周期为1ms
				calculate_attitude(&attitude, 0.001) ; //姿态解算
				// 计算磁力计偏航角（用于测试和对比）
				imu_9.mag_yaw_test = atan2(imu_9.f_mag[1],imu_9.f_mag[0])*57.2957795131f;
				// 时间戳递增
				imu_9.time_tick++;
				// 根据设定的输出模式输出数据到VOFA+等上位机
				data_output_mode(imu_9.output_mode);  //数据输出,vofa+查看曲线图形
			}

			// 重置定时器计数器
			TimerCount = 0;
		}

	}

}
