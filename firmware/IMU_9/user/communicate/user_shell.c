/*
 * user_shell.c
 * 
 *  Description: 用户Shell命令实现模块
 *               定义和实现IMU系统的各种Shell命令，包括校准、复位、数据输出等
 */
#include "user_shell.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
#include "debug.h"
#include "imu_9.h"
#include "in_flash.h"

// 用户Shell调试开关(0=关闭调试，1=开启调试)
#define user_shell_debug 0

// 外部串口句柄引用
extern UART_HandleTypeDef huart1;
// Shell输出函数定义(使用USB输出)
#define shell_printf usb_printf

/**
 * @brief 校准命令处理函数
 * @param context Shell上下文指针
 * @param argc 参数个数
 * @param argv 参数数组
 * @return int 执行结果(0=成功)
 * @note  支持加速度计+陀螺仪校准(a+g)和磁力计校准(mag)
 */
int cmd_cali(void *context, int argc, char **argv)
{
// 在这里执行校准命令的逻辑
#if user_shell_debug
    // 调试模式下输出参数信息
    shell_printf("cmd_res_read...parm-num:%d\n", argc);
#endif
    // 检查是否有参数传入
    if (argc >= 1)
    {
    	// 检查是否为加速度计+陀螺仪校准命令
    	if(strcmp(*argv,"a+g")==0)
    	{
    		shell_printf("cali a+g \r\n");  // 输出校准提示信息
    		imu_9.shell_cmd_ok = 1;         // 设置命令就绪标志
    		imu_9.cali_flag = 1;            // 设置加速度计+陀螺仪校准标志

    	}
    	// 检查是否为磁力计校准命令
    	if(strcmp(*argv,"mag")==0)
    	{
    		shell_printf("cali mag \r\n");  // 输出校准提示信息
    		imu_9.shell_cmd_ok = 1;         // 设置命令就绪标志
    		imu_9.cali_flag = 2;            // 设置磁力计校准标志
    	}

    }
    return 0; // 返回执行结果，根据需要进行修改
}

/**
 * @brief 复位命令处理函数
 * @param context Shell上下文指针
/// @param argc
/// @param argv
/// @return
int cmd_reset(void *context, int argc, char **argv)
{
    (void)context;
    (void)argc;
    (void)argv;
// 在这里执行 read 命令的逻辑
#if user_shell_debug
    shell_printf("cmd_reset...parm-num:%d\n", argc);
#endif
    __disable_fault_irq();
    NVIC_SystemReset();



    return 0; // 返回执行结果，根据需要进行修改
}

int cmd_restore(void *context, int argc, char **argv)
{
    (void)context;
    (void)argc;
    (void)argv;
// 在这里执行 read 命令的逻辑
#if user_shell_debug
    shell_printf("cmd_reset...parm-num:%d\n", argc);
#endif

    HAL_FLASH_Unlock();
    if (FLASH_ErasePage(USER_FLASH_ADDR_START,1) != 0)
    {
        HAL_FLASH_Lock();
        shell_printf("restore failed\r\n");
        return -1;
    }
    HAL_Delay(5);
    HAL_FLASH_Lock();
    HAL_Delay(500);
    __disable_fault_irq();
    NVIC_SystemReset();



    return 0; // 返回执行结果，根据需要进行修改
}

/// @brief 读ad 值
/// @param context
/// @param argc
/// @param argv
/// @return
int cmd_output(void *context, int argc, char **argv)
{
// 在这里执行 read 命令的逻辑
#if user_shell_debug
    shell_printf("cmd_ad_read...parm-num:%d\n", argc);
#endif

    if (argc >= 1)
    {
    	if(strcmp(*argv,"euler")==0)
    	{
    		shell_printf("output euler \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 0;
    	}
    	if(strcmp(*argv,"quaternion")==0)
    	{
    		shell_printf("output quaternion \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 1;
    	}

    	if(strcmp(*argv,"earth_a")==0)
    	{
    		shell_printf("output earth_a \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 2;
    	}

    	if(strcmp(*argv,"acc")==0)
    	{
    		shell_printf("output acc \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 3;
    	}

    	if(strcmp(*argv,"gyro")==0)
    	{
    		shell_printf("output gyro \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 4;
    	}

    	if(strcmp(*argv,"mag")==0)
    	{
    		shell_printf("output mag \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 5;
    	}

    	if(strcmp(*argv,"acc_gyro_mag")==0)
    	{
    		shell_printf("output acc_gyro_mag \r\n");
    		imu_9.shell_cmd_ok = 1;
    		imu_9.output_flag = 1;
    		imu_9.output_mode = 6;
    	}
    }

    return 0; // 返回执行结果，根据需要进行修改
}


int cmd_version_read(void *context, int argc, char **argv)
{
// 在这里执行 read 命令的逻辑
#if user_shell_debug
    shell_printf("cmd_version_read...parm-num:%d\n", argc);
#endif
    if (argc == 1)
    {
        shell_printf("Param1: %s\n", argv[0]);
    }

    return 0; // 返回执行结果，根据需要进行修改
}


int cmd_modify_freq(void *context, int argc, char **argv)
{
	(void)context;
	if (argc == 1 && argv != NULL && argv[0] != NULL)
	{
		char *end = NULL;
		unsigned long value = strtoul(argv[0], &end, 10);
		if (end != argv[0] && *end == '\0' && value >= 1UL && value <= 65535UL)
		{
			imu_9.output_freq = (uint16_t)value;
			shell_printf("output interval: %lu ms\r\n", value);
			return 0;
		}
	}
	shell_printf("usage: cmd freq <1-65535>\r\n");
	return -1;
}


static console_cmds_t cmds[] = {
    {"cali", cmd_cali, NULL},
    {"reset", cmd_reset, NULL},
	{"restore", cmd_restore, NULL},
    {"output", cmd_output, NULL},
	{"freq", cmd_modify_freq, NULL},


};
/*console*/
static bsp_console_parm console_parm = {
    .uart_port = &huart1,
    .tbl = (console_cmds_t *)cmds,
    .prompt = 0,
    .head = {0}};

void user_shell_init(void)
{
    char addr_str[10] = {0};

    strcpy(console_parm.head, addr_str);

    console_driver_init(&console_parm);
    const size_t command_count = sizeof(cmds) / sizeof(cmds[0]);
    for (size_t i = 1U; i < command_count; ++i) // 链表初始化
    {
        cmds[i - 1].argv1_tbl = &cmds[i];
    }
}
int user_shell_recive_bytes(uint8_t *data, int len)
{
    int ret = 0;
    ret = shell_console_hande(data, len);

    return ret;
}

void user_shell_console_process()
{
}
