/*
 * data_filter.c
 * 
 *  Description: 数字滤波器模块
 *               提供高通滤波、低通滤波和滑动窗口滤波等多种滤波算法
 */

#include "data_filter.h"
#include "stdlib.h"

/**
 * @brief  高通滤波器
 * @param  in 输入数据
 * @param  out 滤波输出数据指针
 * @return void
 * @note   实现一阶RC高通滤波器，截止频率由HP_CUT_FRQ定义
 */
void high_pass_filter(float in, float *out)
{
	if (out == NULL)
	{
		return;
	}
	float rc, coff;				// RC时间常数和滤波系数
	static float in_p, out_p;	// 上一次的输入和输出值(静态变量保存历史值)

	// 计算RC时间常数 (R*C = 1/(2*π*fc))
	rc = 1.0f / 2.0f / Pi / (float)HP_CUT_FRQ;
	// 计算滤波系数
	coff = rc / (rc + 1 / SAMPLE_RATE);
	// 高通滤波公式: y(k) = α * [x(k) - x(k-1) + y(k-1)]
	*out = (in - in_p + out_p) * coff;

	// 保存当前值作为下次计算的历史值
	out_p = *out;
	in_p = in;
}

/**
  * @brief  一阶RC低通滤波器实现
  * @param  Vi 当前输入数据 Vi(k)
  * @param  Vo 滤波输出数据指针 Vo(k)
  * @return void
  * @note   实现截止频率为2Hz的RC低通滤波器，用于去除高频噪声
  */
void LowPassFilter_RC(float Vi, float *Vo)
{
	float CutFrq, RC, Cof1, Cof2;	// 截止频率、RC时间常数、滤波系数
	static float previous_output = 0.0f;

	if (Vo == NULL)
	{
		return;
	}
	
	//低通滤波器参数设置，截止频率 = 2 Hz
	CutFrq = 2.0f;
	// 计算RC时间常数
	RC = (float)1.0f/2.0f/Pi/CutFrq;
	// 计算滤波系数
	Cof1 = 1.0f/(1.0f+RC*SAMPLE_RATE);		// 输入系数
	Cof2 = RC*SAMPLE_RATE/(1.0f+RC*SAMPLE_RATE);	// 反馈系数
	// 低通滤波公式: y(k) = a1*x(k) + a2*y(k-1)
	*Vo = Cof1 * Vi + Cof2 * previous_output;

	// 更新历史输出值
	previous_output = *Vo;
}

/**
 * @brief  冒泡排序算法
 * @param  arr 待排序数组指针
 * @param  len 数组长度
 * @return void
 * @note   实现从小到大的冒泡排序，用于中值滤波等应用
 */
void bubblesort(int32_t *arr, uint8_t len) // 小--》大
{
	if (arr == NULL || len < 2U)
	{
		return;
	}
	int32_t temp;	// 临时变量用于交换
	uint8_t i, j;	// 循环计数器
	
	// 外循环控制排序趟数，n个数需要n-1趟
	for (i = 0; i < len - 1; i++) /* 外循环为排序趟数，len个数进行len-1趟 */
	{
		// 内循环控制每趟的比较次数
		for (j = 0; j < len - 1 - i; j++)
		{ /* 内循环为每趟比较的次数，第i趟比较len-i次 */
			// 比较相邻元素，如果前者大于后者则交换
			if (arr[j] > arr[j + 1])
			{ /* 相邻元素比较，若逆序则交换（升序为左大于右，降序反之） */
				temp = arr[j];			// 暂存较大值
				arr[j] = arr[j + 1];	// 较小值前移
				arr[j + 1] = temp;		// 较大值后移
			}
		}
	}
}

/**
 * @brief  滑动窗口均值滤波器
 * @param  data 当前输入数据
 * @param  buf  滑动窗口缓冲区指针
 * @param  len  窗口长度
 * @return int16_t 滤波后的输出值
 * @note   实现滑动窗口平均滤波，有效平滑随机噪声
 */
int16_t window_filter(int16_t data, int16_t *buf, uint8_t len)
{
	if (buf == NULL || len == 0U)
	{
		return data;
	}
	uint8_t i;		// 循环计数器
	int32_t sum = 0;	// 累加和(使用32位防止溢出)

	// 数据左移，为新数据腾出位置
	for (i = 1; i < len; i++)
	{
		buf[i - 1] = buf[i];	// 将窗口数据整体左移一位
	}
	buf[len - 1] = data;	// 将新数据放入窗口末尾

	// 计算窗口内所有数据的累加和
	for (i = 0; i < len; i++)
	{
		sum += buf[i];
	}

	// 计算平均值
	sum /= len;

	// 返回滤波结果
	return (int16_t)sum;
}

