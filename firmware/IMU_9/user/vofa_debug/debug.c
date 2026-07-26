/*
 * debug.c
 *
 * Description: 调试输出模块
 *              提供串口和USB调试输出功能，支持VOFA+等上位机数据可视化
 */

#include "stdio.h"
#include "debug.h"
#include "math.h"
#include "stdarg.h"
#include "usbd_cdc_if.h"

// 串口句柄外部引用
extern UART_HandleTypeDef huart1;

// 状态消息数组，用于测试串口通信
uint8_t StaMessages[4] = {0x11, 0x22, 0x33, 0x44};
// 串口接收缓冲区
uint8_t RxBuffer[20];

/**
 * @brief 重定向printf函数到串口UART1
 * @param ch 要输出的字符
 * @param f  文件指针(未使用)
 * @return int 输出的字符
 * @note  将标准C库的printf函数重定向到串口输出
 */
int fputc(int ch, FILE *f)
{
  // 通过UART1发送单个字符
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
  return ch;
}

/**
 * @brief 重写printf底层函数，支持格式化输出到串口
 * @param file 文件描述符(未使用)
 * @param ptr  数据缓冲区指针
 * @param len  数据长度
 * @return int32_t 发送的字节数
 * @note  系统级函数，支持printf等格式化输出
 */
int _write(int32_t file, uint8_t *ptr, int32_t len)
{
	// 通过UART1发送数据缓冲区
	HAL_UART_Transmit(&huart1, ptr, len, HAL_MAX_DELAY);
  return len;
}

/**
 * @brief 重定向getchar和scanf函数到串口UART1
 * @param f 文件指针(未使用)
 * @return int 接收到的字符
 * @note  将标准C库的输入函数重定向到串口接收
 */
int fgetc(FILE *f)
{
  uint8_t ch = 0;
  // 通过UART1接收单个字符
  HAL_UART_Receive(&huart1, &ch, 1, 0xffff);
  return ch;
}

/**
 * @brief 串口调试初始化函数
 * @param void
 * @return void
 * @note  启动串口中断发送和接收
 */
void uart_debug_init(void)
{
  // 启动串口中断发送测试消息
  HAL_UART_Transmit_IT(&huart1, (uint8_t *)StaMessages, sizeof(StaMessages));
  // 启动串口中断接收，设置为接收1字节触发中断
  HAL_UART_Receive_IT(&huart1, (uint8_t *)RxBuffer, 1); // 调用中断接收函数，接收长度设为1，接收一个字节进一次中断
}

/**
 * @brief 串口接收完成中断回调函数
 * @param huart 串口句柄指针
 * @return void
 * @note  串口接收到数据后自动回发，并重新启动接收中断
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  UNUSED(huart);  // 防止编译器警告未使用参数
  // 将接收到的数据立即回发
  HAL_UART_Transmit(&huart1, (uint8_t *)RxBuffer, 1, 0xFFFF); // 发送接收到的数据
  // 重新启动接收中断(单次中断需要重新开启)
  HAL_UART_Receive_IT(&huart1, (uint8_t *)RxBuffer, 1);       // 再开启接收中断（因为里面中断只会触发一次，因此需要再次开启）
}

/**
 * @brief VOFA+ FireWater协议输出函数(串口版本)
 * @param s1 第一个浮点数据
 * @param s2 第二个浮点数据
 * @param s3 第三个浮点数据
 * @return void
 * @note  使用CSV风格字符串流输出，适合VOFA+上位机显示波形
 */
void vofa_FireWater_output(float s1, float s2, float s3)
{
  	// 以CSV格式输出数据，格式为"simples:数据1,数据2,数据3\n"
  	printf("simples:%f,%f,%f\n", s1, s2,s3);
}

/**
 * @brief VOFA+ JustFloat协议输出函数(串口版本)
 * @param s1 第一个浮点数据
 * @param s2 第二个浮点数据
 * @param s3 第三个浮点数据
 * @param s4 第四个浮点数据
 * @return void
 * @note  使用纯十六进制浮点传输，传输效率高但不直观
 */
void vofa_JustFloat_output(float s1, float s2, float s3, float s4)
{
  // 浮点数据数组
  float data[4];
  // 帧尾标识符(固定的4字节标识)
  uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7f};
  
  // 组装发送数据
  data[0] = s1;
  data[1] = s2;
  data[2] = s3;
  data[3] = s4;
  // 发送4个浮点数的原始字节数据
  HAL_UART_Transmit(&huart1, (uint8_t *)data, sizeof(float) * 4, 100); // 发送数据
  // 发送帧尾标识符
  HAL_UART_Transmit(&huart1, tail, 4, 100);
}

/**
 * @brief USB虚拟串口格式化输出函数
 * @param format 格式化字符串
 * @param ... 可变参数列表
 * @return void
 * @note  类似printf功能，但通过USB CDC输出到PC端
 */
void usb_printf(const char *format, ...)
{
    va_list args;           // 可变参数列表
    int formatted_length;   // 格式化后的字符串长度
    uint8_t buf[APP_TX_DATA_SIZE];  // 发送缓冲区

    if (format == NULL)
    {
        return;
    }
    // 开始处理可变参数
    va_start(args, format);
    // 格式化字符串到缓冲区
    formatted_length = vsnprintf((char *)buf, APP_TX_DATA_SIZE, format, args);
    // 结束可变参数处理
    va_end(args);
    // 通过USB CDC发送数据
    if (formatted_length <= 0)
    {
        return;
    }
    size_t transmit_length = (size_t)formatted_length;
    if (transmit_length >= sizeof(buf))
    {
        transmit_length = sizeof(buf) - 1U;
    }
    (void)CDC_Transmit_FS(buf, (uint16_t)transmit_length);
}

/**
 * @brief USB数据发送函数
 * @param Buf 发送数据缓冲区指针
 * @param Len 发送数据长度
 * @return void
 * @note  直接通过USB CDC发送原始数据
 */
void usb_send_data(uint8_t* Buf, uint16_t Len)
{
	// 通过USB CDC接口发送数据
	CDC_Transmit_FS(Buf,Len);
}

/**
 * @brief VOFA+ JustFloat协议USB输出函数
 * @param s1 第一个浮点数据
 * @param s2 第二个浮点数据
 * @param s3 第三个浮点数据
 * @param s4 第四个浮点数据
 * @return void
 * @note  使用纯十六进制浮点传输，通过USB输出到PC端
 */
void vofa_JustFloat_USB_output(float s1, float s2, float s3, float s4)
{
  // 浮点数据数组
  float data[4];
  // 帧尾标识符(固定的4字节标识)
  uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7f};
  // 合并后的发送数组
  uint8_t mergedArray[sizeof(data) + sizeof(tail)];

  // 组装发送数据
  data[0] = s1;
  data[1] = s2;
  data[2] = s3;
  data[3] = s4;
  
  // 将浮点数据和帧尾合并到一个数组中
  memcpy(mergedArray, data, sizeof(data));                    // 复制浮点数据
  memcpy(mergedArray + sizeof(data), tail, sizeof(tail));     // 复制帧尾标识

  // 通过USB CDC一次性发送完整数据包
  CDC_Transmit_FS((uint8_t *)mergedArray, sizeof(data) + sizeof(tail)); // 发送数据
}

/**
 * @brief VOFA+ FireWater协议USB输出函数
 * @param s1 第一个浮点数据
 * @param s2 第二个浮点数据
 * @param s3 第三个浮点数据
 * @param s4 第四个浮点数据
 * @return void
 * @note  使用CSV风格字符串流输出，通过USB输出到PC端
 */
void vofa_FireWater_USB_output(float s1, float s2, float s3,float s4)
{
	// 以CSV格式通过USB输出数据，格式为"simples:数据1,数据2,数据3,数据4\n"
	usb_printf("simples:%f,%f,%f,%f\n", s1, s2,s3,s4);
}
