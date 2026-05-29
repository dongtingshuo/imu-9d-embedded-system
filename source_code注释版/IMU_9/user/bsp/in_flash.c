/*
 * in_flash.c
 *
 * Description: 内部Flash存储模块
 *              提供STM32内部Flash的读写、擦除操作，用于保存校准参数等非易失性数据
 */
#include "in_flash.h"

// 联合体，用于数据类型转换
union_t  f_data;

/**
 * @brief 内部Flash写入函数(无检查版本)
 * @param WriteAddr 写入地址
 * @param pBuffer   数据缓冲区指针
 * @param NumToWrite 写入字节数
 * @return void
 * @note  直接写入Flash，不进行擦除检查，需要确保目标区域已擦除
 */
void STMFLASH_Write_NoCheck(uint32_t WriteAddr, uint8_t *pBuffer, uint32_t NumToWrite)
{
    // 按双字(8字节)为单位写入Flash
    for(int i=0;i<(NumToWrite>>3);i++)
    {
  	  // 调用HAL库函数写入双字数据
  	  HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,WriteAddr,f_data.eight[i]);
  	  WriteAddr += 8;  // 地址递增8字节
    }
}

/**
 * @brief 内部Flash页擦除函数
 * @param pageAddress 擦除的起始地址
 * @param nbPages     擦除页数
 * @return int 0-成功，-1-失败
 * @note  STM32G4系列Flash以页为单位擦除，每页2KB
 */
int FLASH_ErasePage(uint32_t pageAddress, uint32_t nbPages)
{
	uint32_t pageError = 0;  // 擦除错误页码
	FLASH_EraseInitTypeDef eraseInit;  // 擦除初始化结构体
	
	// 配置擦除参数
	eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;  // 页擦除模式
	eraseInit.Page = (pageAddress - FLASH_BASE)/PAGE_SIZE;  // 计算页号
	eraseInit.Banks = FLASH_BANK_1;  // Flash银行1
	eraseInit.NbPages = nbPages;     // 擦除页数
	
	// 执行擦除操作
	if(HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK)
	{
		return -1;  // 擦除失败
	}
	return 0;  // 擦除成功
}

/**
 * @brief 内部Flash写入函数(带擦除检查)
 * @param WriteAddr  写入地址
 * @param pBuffer    数据缓冲区指针
 * @param NumToWrite 写入字节数
 * @return void
 * @note  写入前会读取原有数据，只擦除必要的页，保护其他数据
 */
void STMFLASH_Write(uint32_t WriteAddr, uint8_t *pBuffer, uint32_t NumToWrite)
{
	uint8_t STMFLASH_BUF[PAGE_SIZE];  // 页缓冲区
	uint32_t secpos;    // 扇区位置
	uint16_t secoff;    // 扇区内偏移
	uint16_t secremain; // 扇区内剩余字节数
	uint16_t i;         // 循环计数器
	uint32_t offaddr;   // 相对于用户Flash起始地址的偏移

	// 解锁Flash，允许写入操作
	HAL_FLASH_Unlock();
	// 计算相对于用户Flash区域的偏移地址
	offaddr = WriteAddr - USER_FLASH_ADDR_START;
	// 计算在哪一页
	secpos = offaddr / PAGE_SIZE;
	// 计算页内偏移
	secoff = (offaddr % PAGE_SIZE);
	// 计算该页剩余空间
	secremain = PAGE_SIZE  - secoff;
	// 如果要写入的数据不超过该页剩余空间，则限制写入长度
	if (NumToWrite <= secremain)
		secremain = NumToWrite;
//	while (1)  // 开始写入循环
//	{
		STMFLASH_Read(secpos * PAGE_SIZE + USER_FLASH_ADDR_START, STMFLASH_BUF, PAGE_SIZE);
//		for (i = 0; i < secremain; i++)
//		{
//			if (STMFLASH_BUF[secoff + i] != 0XFFFFFFFF)
//				break;
//		}
//		if (i < secremain)
//		{
			FLASH_ErasePage(secpos * PAGE_SIZE + USER_FLASH_ADDR_START,1);
			for (i = 0; i < secremain; i++)
			{
				f_data.one[i + secoff] = pBuffer[i];
			}
			STMFLASH_Write_NoCheck(secpos * PAGE_SIZE + USER_FLASH_ADDR_START, STMFLASH_BUF, PAGE_SIZE);
//		}
//		else
//			STMFLASH_Write_NoCheck(WriteAddr, pBuffer, secremain);
//		if (NumToWrite == secremain)
//			break;
//		else
//		{
//			secpos++;
//			secoff = 0;
//			pBuffer += secremain;
//			WriteAddr += secremain;
//			NumToWrite -= secremain;
//			if (NumToWrite > (PAGE_SIZE))
//				secremain = PAGE_SIZE;
//			else
//				secremain = NumToWrite;
//		}
//	};
	HAL_FLASH_Lock();
}

void STMFLASH_Read(uint32_t ReadAddr, uint8_t *pBuffer, uint32_t NumToRead)
{
	uint64_t data;
	uint32_t temp1,temp2;

	temp1 = NumToRead/8;
	temp2 = NumToRead%8;
	if(temp2>0)
	{
		temp1 = temp1 + 1 ;

	}
	 for(uint32_t i=0; i<(PAGE_SIZE>>3); i++)
	  {
		 data = *(__IO uint64_t *)(USER_FLASH_ADDR_START+i*8);
	    f_data.eight[i] = data;
	  }

     for(int i=0;i<NumToRead;i++)
     {
    	 pBuffer[i] = f_data.one[ReadAddr - USER_FLASH_ADDR_START+i];

     }
}


