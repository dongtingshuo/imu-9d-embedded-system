/*
 * IIC_bus.c
 *
 *  Description: I2C总线驱动模块
 *               提供I2C1和I2C3总线的寄存器读写接口，支持不同的内存地址大小
 */
#include "IIC_bus.h"

// 外部I2C句柄引用
extern I2C_HandleTypeDef hi2c1;  // I2C1总线句柄(用于磁力计)
extern I2C_HandleTypeDef hi2c3;  // I2C3总线句柄(用于加速度计+陀螺仪)

/**
  * @brief  通过I2C1总线向设备寄存器写入数据
  * @param  DevAddr    设备在总线上的地址
  * @param  MemAddSize 内存地址大小(字节数)
  * @param  Reg        目标寄存器地址
  * @param  pData      要写入的数据指针
  * @param  Length     数据长度(字节)
  * @retval BSP状态 (HAL_OK=成功, HAL_ERROR=失败)
  * @note   内部静态函数，仅供本模块内部调用
  */
static int32_t I2C1_WriteReg(uint16_t DevAddr, uint16_t Reg, uint16_t MemAddSize, uint8_t *pData, uint16_t Length)
{
  // 调用HAL库函数执行I2C内存写操作，超时时间1000ms
  if(HAL_I2C_Mem_Write(&hi2c1, DevAddr, Reg, MemAddSize, pData, Length, 1000) == HAL_OK)
  {
    return HAL_OK;    // 写入成功
  }

  return HAL_ERROR;   // 写入失败
}

/**
  * @brief  通过I2C1总线从设备寄存器读取数据
  * @param  DevAddr    设备在总线上的地址
  * @param  MemAddSize 内存地址大小(字节数)
  * @param  Reg        目标寄存器地址
  * @param  pData      读取数据存储指针
  * @param  Length     数据长度(字节)
  * @retval BSP状态 (HAL_OK=成功, HAL_ERROR=失败)
  * @note   内部静态函数，仅供本模块内部调用
  */
static int32_t I2C1_ReadReg(uint16_t DevAddr, uint16_t Reg, uint16_t MemAddSize, uint8_t *pData, uint16_t Length)
{
  // 调用HAL库函数执行I2C内存读操作，超时时间1000ms
  if (HAL_I2C_Mem_Read(&hi2c1, DevAddr, Reg, MemAddSize, pData, Length, 1000) == HAL_OK)
  {
    return HAL_OK;    // 读取成功
  }

  return HAL_ERROR;   // 读取失败
}

/**
  * @brief  通过I2C1总线向设备的8位寄存器写入数据
  * @param  DevAddr Device address on Bus.
  * @param  Reg    The target register address to write
  * @param  pData  The target register value to be written
  * @param  Length buffer size to be written
  * @retval BSP status
  */
int32_t BSP_I2C1_WriteReg(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
{
  if(I2C1_WriteReg(DevAddr, Reg, I2C_MEMADD_SIZE_8BIT, pData, Length) == 0)
  {
	 return HAL_OK;
  }
  return HAL_ERROR;
}


/**
  * @brief  Read a 8bit register of the device through BUS
  * @param  DevAddr Device address on BUS
  * @param  Reg     The target register address to read
  * @param  pData   Pointer to data buffer
  * @param  Length  Length of the data
  * @retval BSP status
  */
int32_t BSP_I2C1_ReadReg(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
{
  if(I2C1_ReadReg(DevAddr, Reg, I2C_MEMADD_SIZE_8BIT, pData, Length) == HAL_OK)
  {
	 return HAL_OK;
  }
  return HAL_ERROR;
}

/**
  * @brief  Read a register of the device through BUS
  * @param  DevAddr    Device address on BUS
  * @param  MemAddSize Size of internal memory address
  * @param  Reg        The target register address to read
  * @param  pData      The target register value to be read
  * @param  Length     data length in bytes
  * @retval BSP status
  */
static int32_t I2C3_ReadReg(uint16_t DevAddr, uint16_t Reg, uint16_t MemAddSize, uint8_t *pData, uint16_t Length)
{
  if (HAL_I2C_Mem_Read(&hi2c3, DevAddr, Reg, MemAddSize, pData, Length, 1000) == HAL_OK)
  {
    return HAL_OK;
  }

  return HAL_ERROR;
}


static int32_t I2C3_WriteReg(uint16_t DevAddr, uint16_t Reg, uint16_t MemAddSize, uint8_t *pData, uint16_t Length)
{
  if(HAL_I2C_Mem_Write(&hi2c3, DevAddr, Reg, MemAddSize, pData, Length, 1000) == HAL_OK)
  {
    return HAL_OK;
  }

  return HAL_ERROR;
}

/**
  * @brief  Write a 8bit value in a register of the device through BUS.
  * @param  DevAddr Device address on Bus.
  * @param  Reg    The target register address to write
  * @param  pData  The target register value to be written
  * @param  Length buffer size to be written
  * @retval BSP status
  */
int32_t BSP_I2C3_WriteReg(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
{
  if(I2C3_WriteReg(DevAddr, Reg, I2C_MEMADD_SIZE_8BIT, pData, Length) == 0)
  {
	 return HAL_OK;
  }
  return HAL_ERROR;
}


/**
  * @brief  Read a 8bit register of the device through BUS
  * @param  DevAddr Device address on BUS
  * @param  Reg     The target register address to read
  * @param  pData   Pointer to data buffer
  * @param  Length  Length of the data
  * @retval BSP status
  */
int32_t BSP_I2C3_ReadReg(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
{
  if(I2C3_ReadReg(DevAddr, Reg, I2C_MEMADD_SIZE_8BIT, pData, Length) == HAL_OK)
  {
	 return HAL_OK;
  }
  return HAL_ERROR;
}



///**
//  * @brief  Write a 16bit value in a register of the device through BUS.
//  * @param  DevAddr Device address on Bus.
//  * @param  Reg    The target register address to write
//  * @param  pData  The target register value to be written
//  * @param  Length buffer size to be written
//  * @retval BSP status
//  */
//int32_t BSP_I2C2_WriteReg16(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
//{
//  if(I2C1_WriteReg(DevAddr, Reg, I2C_MEMADD_SIZE_16BIT, pData, Length) == 0)
//  {
//	 return HAL_OK;
//  }
//  return HAL_ERROR;
//}
//
///**
//  * @brief  Read a 16bit register of the device through BUS
//  * @param  DevAddr Device address on BUS
//  * @param  Reg     The target register address to read
//  * @param  pData   Pointer to data buffer
//  * @param  Length  Length of the data
//  * @retval BSP status
//  */
//int32_t BSP_I2C2_ReadReg16(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
//{
//  if(I2C1_ReadReg(DevAddr, Reg, I2C_MEMADD_SIZE_16BIT, pData, Length) == 0)
//  {
//	 return HAL_OK;
//  }
//  return HAL_ERROR;
//}

