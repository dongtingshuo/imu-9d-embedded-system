/*
 * shell_driver.c
 * 
 *  Description: Shell命令行驱动模块
 *               提供命令解析、参数处理和命令执行功能
 */

#include "shell_driver.h"
#include "string.h"
#include "stdio.h"

// Shell调试开关(0=关闭调试，1=开启调试)
#define shell_debug  0

// Shell控制台参数指针(全局静态变量)
static bsp_console_parm *shell_con=0;
// Shell上下文结构体实例
shell_context_struct shell_context={0};

/**
 * @brief 解析和执行Shell命令
 * @param context Shell上下文指针
 * @param command 输入的命令字符串
 * @return void
 * @note  解析命令头、命令名和参数，然后查找并执行对应的命令函数
 */
static void parseCommand(shell_context_struct *context, const char* command) {
     // 命令字符串副本(用于字符串分割操作)
     char commandCopy[SHELL_BUFFER_SIZE+1];  // 复制命令，以便进行修改
     char *cmd_ptr;                          // 命令指针
	 char* argv[10] = {0};                   // 参数数组
	 char* param=NULL;                       // 参数指针
	 int valid_cmd=0;                        // 有效命令标志
	 char* cmd_head;                         // 命令头指针
	 const char *header="cmd";               // 默认命令头

     // 复制命令字符串到工作缓冲区
     if (context == NULL || command == NULL)
     {
         return;
     }
     (void)snprintf(commandCopy, sizeof(commandCopy), "%s", command);
     // 命令表指针
     console_cmds_t *cmds=NULL;

     // 检查Shell控制台是否已初始化
     if(shell_con==0)
         {
        	 return ;  // 控制台未初始化，直接返回
         }

     // 提取命令头(以空格分割的第一个词)
     cmd_head = strtok(commandCopy, " \t\r\n");
     if (cmd_head == NULL)
     {
         return;
     }
     // 验证命令头是否匹配(检查自定义头或默认"cmd"头)
     if((strcmp(shell_con->head,cmd_head)!=0)&&(strcmp(cmd_head,header)!=0))//
     {
#if shell_debug
    	 // 调试模式下输出错误信息
    	 usb_printf("parseAddrCommand err: %s\n", cmd_head);
#endif
				 return;  // 命令头不匹配，返回
     }

     // 提取实际命令名(命令头后的第一个词)
     char* cmd = strtok(NULL, " \t\r\n");
     if (cmd == NULL)
     {
         usb_printf("Missing command.\r\n");
         return;
     }

     // 获取命令表指针
     cmds=shell_con->tbl;
     // 如果提取到有效命令名，开始查找匹配的命令
     if (cmd != NULL) {
    	 // 遍历命令表，查找匹配的命令
    	 while(cmds!=NULL)
    	 {
    		 // 获取当前命令表项的命令名
    		 cmd_ptr=cmds->name;
    		 // 比较输入命令与命令表中的命令名
			 if (strcmp(cmd, cmd_ptr) == 0)
			 {
#if shell_debug
				 // 调试模式下输出找到的命令
				 usb_printf("parseCommand cmd: %s\n", cmd);
#endif
				 valid_cmd=1;  // 标记找到有效命令
				 int param_len=0;  // 参数计数器
				 
				 // 提取第一个参数
				 param = strtok(NULL, " \t\r\n");
				 // 循环提取所有参数(最多9个)
				 while((param!=NULL)&&(param_len<9))
				 {
#if shell_debug
					 // 调试模式下输出每个参数
					 usb_printf("Param: %s\r\n", param);
#endif
					 // 将参数存入参数数组
					 argv[param_len]=param;
					 param_len++;  // 参数计数增加
					 // 防止参数溢出
					 if(param_len>=10)
					 {
						 return;
					 }
					 // 提取下一个参数
					 param = strtok(NULL, " \t\r\n");
				 }

				 // 调用找到的命令函数，传入上下文、参数个数和参数数组
				 cmds->cmd(context,param_len,argv);

			 }
			 cmds=cmds->argv1_tbl;
    	 }

     }
     if(valid_cmd==0)
     {
    	 usb_printf("Invalid command....\r\n");
     }



 }

static int shell_driver_main_loop(uint8_t ch)
{

   if (shell_context.c_pos >= SHELL_BUFFER_SIZE - 1U)
   {
	   shell_context.c_pos=0;
	   usb_printf("shell_driver_main_loop pos err \r\n");
	   return -1;
   }
   shell_context.line[shell_context.c_pos++]=ch;

   if(ch=='\n')//检测到换行符，增加\0
   {
	   shell_context.line[shell_context.c_pos]='\0';
	   parseCommand(&shell_context, shell_context.line);
	   shell_context.c_pos=0;//解析完清0

   }

	return 0;
}


int shell_console_hande(uint8_t *dat,uint16_t len)
{
	while(len--)
	{
		shell_driver_main_loop(*dat++);
	}

	return 0;

}



void console_driver_init(bsp_console_parm *p_cnl_parm)
{
  if(p_cnl_parm==0)
  {
	  usb_printf("console_driver_init prr is null \r\n");
	  return;
  }
  shell_con=p_cnl_parm;
  shell_context.c_pos=0;


}






