/*
 * @file my_math.c
 * @brief 自定义数学函数库
 * @description 为IMU姿态计算提供优化的数学运算函数，包括三角函数、开方等
 * @details
 * - 提供快速平方根、三角函数、反三角函数等数学运算
 * - 针对嵌入式系统优化，减少浮点运算复杂度
 * - 为姿态解算算法提供基础数学支持
 */
#include "my_math.h"

/**
 * @brief 快速平方根计算函数
 * @param number 需要开方的数值
 * @return 平方根值
 * @note 
 * - 使用经典的Quake III快速平方根倒数算法
 * - 通过位操作和牛顿-拉夫逊法快速逼近
 * - 精度足够满足姿态计算需求，速度比标准库函数快
 */
float fast_sqrt(float number)
{
	long i;                         // 用于位操作的整型变量
	float x, y;                     // 中间计算变量
	const float f = 1.5F;          // 牛顿-拉夫逊法常数

	x = number * 0.5F;             // 输入值的一半
	y = number;                    // 保存原始输入值
	i = * ( long * ) &y;           // 将浮点数按位解释为整数
	i = 0x5f3759df - ( i >> 1 );   // 魔法数字，快速估算平方根倒数

	y = * ( float * ) &i;          // 将整数按位解释为浮点数
	y = y * ( f - ( x * y * y ) ); // 第一次牛顿-拉夫逊迭代
	y = y * ( f - ( x * y * y ) ); // 第二次牛顿-拉夫逊迭代
	return number * y;             // 返回平方根值（倒数乘以原数）
}
/**
 * @brief 角度范围转换函数
 * @param angle 输入角度值
 * @return 转换到[-180°, +180°]范围内的角度值
 * @note 将任意角度值标准化到-180°到+180°之间，便于姿态角度计算
 */
float translateAngle(float angle)
{
	while (angle > ANGLE_MAX)      // 如果角度大于180度
		angle -= 360.0f;          // 减去360度直到在范围内
	while (angle < ANGLE_MIN)      // 如果角度小于-180度  
		angle += 360.0f;          // 加上360度直到在范围内
	return angle;                 // 返回标准化后的角度
}
/**
 * @brief 正弦函数近似计算
 * @param angle 输入角度值（度数）
 * @return 正弦值
 * @note 
 * - 使用多项式近似算法实现正弦函数
 * - 先转换为标准角度范围，再转换为弧度
 * - 使用分段线性近似提高精度
 */
float my_sin(float angle)
{
	float sine, rad;                              // 正弦值和弧度值
	angle = translateAngle(angle);               // 将角度标准化到[-180°,+180°]
	rad = angle * PI / 180.0f;                   // 角度转换为弧度

	// 使用泰勒级数的近似公式计算正弦值
	sine = (rad < 0) ? rad * (1.27323954f + 0.405284735f * rad) : 
	                   rad * (1.27323954f - 0.405284735f * rad);
	// 使用二次修正提高精度
	sine = (sine < 0) ? sine * (-0.225f * (sine + 1) + 1) : 
	                    sine * (0.225f * (sine - 1) + 1);
	return sine;                                 // 返回正弦值
}
/**
 * @brief 余弦函数计算
 * @param angle 输入角度值（度数）
 * @return 余弦值
 * @note 利用三角恒等式cos(x) = sin(x + 90°)来计算余弦值
 */
float my_cos(float angle)
{
	return my_sin(angle + 90.0f);    // 余弦等于角度加90度的正弦值
}
/*
 * 正切函数（备用实现）
 * 可以通过sin(x)/cos(x)来实现，但为避免除零错误暂时注释
 */
// float tan(float angle)
// {
//     return my_sin(angle) / my_cos(angle);  // 正切 = 正弦/余弦
// }
/**
 * @brief 反正切函数近似计算
 * @param tan 正切值
 * @return 对应的角度值（度数）
 * @note 
 * - 精度约为±0.09°
 * - 使用分段多项式近似算法
 * - 处理大于1和小于1的情况以保证精度
 */
float arctan1(float tan)
{
	// 根据正切值大小采用不同的近似公式
	float angle = (ABS(tan) > 1.0f) ? 
		// 当|tan| > 1时，使用cot的近似公式
		90.0f - ABS(1.0f / tan) * (45.0f - (ABS(1.0f / tan) - 1.0f) * (14.0f + 3.83f * ABS(1.0f / tan))) :
		// 当|tan| <= 1时，直接使用tan的近似公式
		ABS(tan) * (45.0f - (ABS(tan) - 1.0f) * (14.0f + 3.83f * ABS(tan)));
	
	return (tan > 0) ? angle : -angle;   // 根据正切值符号确定角度符号
}
/**
 * @brief 双参数反正切函数（atan2）
 * @param x X轴坐标值
 * @param y Y轴坐标值  
 * @return 对应的角度值（度数），范围[-180°, +180°]
 * @note 
 * - 精度约为±0.09°
 * - 能够正确处理所有象限的角度计算
 * - 避免了单参数反正切的象限歧义问题
 */
float arctan2(float x, float y)
{
	float tan, angle;

	if (x == 0 && y == 0)          // 原点情况，角度不存在
		return 0;

	if (x == 0)                    // 在Y轴上的情况
	{
		if (y > 0)
			return 90;             // 正Y轴，90度
		else
			return -90;            // 负Y轴，-90度
	}

	if (y == 0)                    // 在X轴上的情况
	{
		if (x > 0)
			return 0;              // 正X轴，0度
		else
			return -180.0f;        // 负X轴，-180度
	}

	tan = y / x;                   // 计算正切值
	angle = arctan1(tan);          // 计算反正切角度
	
	// 根据象限调整角度
	if (x < 0 && angle > 0)        // 第二象限
		angle -= 180.0f;
	else if (x < 0 && angle < 0)   // 第三象限
		angle += 180.0f;
		
	return angle;                  // 返回最终角度
}
/**
 * @brief 反正弦函数计算
 * @param i 正弦值，范围[-1, 1]
 * @return 对应的角度值（度数）
 * @note 
 * - 精度约为±0.09°
 * - 使用恒等式arcsin(x) = arctan(x / sqrt(1 - x²))
 * - 需要确保输入值在有效范围内
 */
float arcsin(float i)
{
	return arctan1(i / fast_sqrt(1 - i * i));  // 利用三角恒等式计算反正弦
}
/*
 * 自然指数函数（备用实现）
 * 使用泰勒级数展开计算e^x，可在需要时启用
 * 当前注释掉以节省程序空间，姿态计算暂不需要指数运算
 */
// /**
//  * @brief 自然指数函数e^x计算
//  * @param x 指数值
//  * @return e^x的计算结果
//  * @note 使用泰勒级数展开，迭代计算直到收敛
//  */
// float exp(float x)
// {
//     if (x == 0) return 1;              // e^0 = 1
//     if (x < 0) return 1 / exp(-x);     // e^(-x) = 1/e^x
// 
//     double y = x, ex_p1 = 0, ex_p2 = 0, ex_p3 = 0, ex_px = 0, ex_tmp = 1, dex_px = 1, tmp;
//     int l;
//     // 泰勒级数迭代计算
//     for (l = 1, tmp = 1; ((ex_px - ex_tmp) > 1e-10 || (ex_px - ex_tmp) < -1e-10) && dex_px > 1e-10; l++)
//     {
//         ex_tmp = ex_px;                             // 保存上次结果
//         tmp *= y;                                   // 计算x^n
//         tmp = tmp / l;                              // 计算x^n/n!
//         ex_p1 += tmp;                               // 级数求和
//         ex_p2 = ex_p1 + tmp * y / (l + 1);         // 预测下一项
//         ex_p3 = ex_p2 + tmp * y * y / (l + 1) / (l + 2);  // 预测下下项
//         dex_px = ex_p3 - ex_p2;                     // 计算差值
//         ex_px = ex_p3 - dex_px * dex_px / (ex_p3 - 2 * ex_p2 + ex_p1);  // Aitken加速
//     }
//     return ex_px + 1;                               // 返回e^x
// }
