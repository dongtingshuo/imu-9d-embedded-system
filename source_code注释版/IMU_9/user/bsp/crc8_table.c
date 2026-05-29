/*
 * @file crc8_table.c
 * @brief CRC8/CRC16校验算法实现模块
 * @description 实现多种CRC校验算法，用于数据传输校验和存储完整性验证
 * @details 
 * - 支持CRC8和CRC16两种校验算法
 * - 提供高位优先和查表法两种实现方式
 * - 适用于通信协议数据校验和存储器数据完整性检查
 */
#include "crc8_table.h"

// CRC8多项式定义
#define CRC8_MODE_X8_X5_x4_1 0X31            // CRC8多项式：x^8+x^5+x^4+1
#define CRC8_MODE_X8_X2_x1_1 0X07            // CRC8多项式：x^8+x^2+x^1+1  
#define CRC8_MODE_X8_X6_x4_x3_x2_x1 0X5E     // CRC8多项式：x^8+x^6+x^4+x^3+x^2+x^1

/*
 * CRC8查找表（预计算值）
 * 采用查表法可以大幅提高CRC计算速度，避免实时多项式运算
 * 下面为注释掉的查找表示例，可根据需要启用以提升性能
 */
// static const uint8_t crc_table[] =
//{
//        0x00,
//        0x07,
//        0x0e,
//        0x09,
//        0x1c,
//        0x1b,
//        0x12,
//        0x15,
//        0x38,
//        0x3f,
//        0x36,
//        0x31,
//        0x24,
//        0x23,
//        0x2a,
//        0x2d,
//        0x70,
//        0x77,
//        0x7e,
//        0x79,
//        0x6c,
//        0x6b,
//        0x62,
//        0x65,
//        0x48,
//        0x4f,
//        0x46,
//        0x41,
//        0x54,
//        0x53,
//        0x5a,
//        0x5d,
//        0xe0,
//        0xe7,
//        0xee,
//        0xe9,
//        0xfc,
//        0xfb,
//        0xf2,
//        0xf5,
//        0xd8,
//        0xdf,
//        0xd6,
//        0xd1,
//        0xc4,
//        0xc3,
//        0xca,
//        0xcd,
//        0x90,
//        0x97,
//        0x9e,
//        0x99,
//        0x8c,
//        0x8b,
//        0x82,
//        0x85,
//        0xa8,
//        0xaf,
//        0xa6,
//        0xa1,
//        0xb4,
//        0xb3,
//        0xba,
//        0xbd,
//        0xc7,
//        0xc0,
//        0xc9,
//        0xce,
//        0xdb,
//        0xdc,
//        0xd5,
//        0xd2,
//        0xff,
//        0xf8,
//        0xf1,
//        0xf6,
//        0xe3,
//        0xe4,
//        0xed,
//        0xea,
//        0xb7,
//        0xb0,
//        0xb9,
//        0xbe,
//        0xab,
//        0xac,
//        0xa5,
//        0xa2,
//        0x8f,
//        0x88,
//        0x81,
//        0x86,
//        0x93,
//        0x94,
//        0x9d,
//        0x9a,
//        0x27,
//        0x20,
//        0x29,
//        0x2e,
//        0x3b,
//        0x3c,
//        0x35,
//        0x32,
//        0x1f,
//        0x18,
//        0x11,
//        0x16,
//        0x03,
//        0x04,
//        0x0d,
//        0x0a,
//        0x57,
//        0x50,
//        0x59,
//        0x5e,
//        0x4b,
//        0x4c,
//        0x45,
//        0x42,
//        0x6f,
//        0x68,
//        0x61,
//        0x66,
//        0x73,
//        0x74,
//        0x7d,
//        0x7a,
//        0x89,
//        0x8e,
//        0x87,
//        0x80,
//        0x95,
//        0x92,
//        0x9b,
//        0x9c,
//        0xb1,
//        0xb6,
//        0xbf,
//        0xb8,
//        0xad,
//        0xaa,
//        0xa3,
//        0xa4,
//        0xf9,
//        0xfe,
//        0xf7,
//        0xf0,
//        0xe5,
//        0xe2,
//        0xeb,
//        0xec,
//        0xc1,
//        0xc6,
//        0xcf,
//        0xc8,
//        0xdd,
//        0xda,
//        0xd3,
//        0xd4,
//        0x69,
//        0x6e,
//        0x67,
//        0x60,
//        0x75,
//        0x72,
//        0x7b,
//        0x7c,
//        0x51,
//        0x56,
//        0x5f,
//        0x58,
//        0x4d,
//        0x4a,
//        0x43,
//        0x44,
//        0x19,
//        0x1e,
//        0x17,
//        0x10,
//        0x05,
//        0x02,
//        0x0b,
//        0x0c,
//        0x21,
//        0x26,
//        0x2f,
//        0x28,
//        0x3d,
//        0x3a,
//        0x33,
//        0x34,
//        0x4e,
//        0x49,
//        0x40,
//        0x47,
//        0x52,
//        0x55,
//        0x5c,
//        0x5b,
//        0x76,
//        0x71,
//        0x78,
//        0x7f,
//        0x6a,
//        0x6d,
//        0x64,
//        0x63,
//        0x3e,
//        0x39,
//        0x30,
//        0x37,
//        0x22,
//        0x25,
//        0x2c,
//        0x2b,
//        0x06,
//        0x01,
//        0x08,
//        0x0f,
//        0x1a,
//        0x1d,
//        0x14,
//        0x13,
//        0xae,
//        0xa9,
//        0xa0,
//        0xa7,
//        0xb2,
//        0xb5,
//        0xbc,
//        0xbb,
//        0x96,
//        0x91,
//        0x98,
//        0x9f,
//        0x8a,
//        0x8d,
//        0x84,
//        0x83,
//        0xde,
//        0xd9,
//        0xd0,
//        0xd7,
//        0xc2,
//        0xc5,
//        0xcc,
//        0xcb,
//        0xe6,
//        0xe1,
//        0xe8,
//        0xef,
//        0xfa,
//        0xfd,
//        0xf4,
//        0xf3,
//};

/**
 * @brief CRC8校验计算函数（高位优先算法）
 * @param ptr 指向待校验数据的指针
 * @param len 待校验数据的长度（字节数）
 * @return 计算得到的CRC8校验值
 * @note 使用多项式：x^8+x^2+x^1+1 (0x07)
 */
uint8_t crc_high_first(uint8_t *ptr, uint32_t len)
{
    uint8_t i;                       // 位计数器
    uint8_t crc = 0x00;             // CRC初始值设为0x00

    while (len--)                   // 逐字节处理输入数据
    {
        crc ^= *ptr++;              // 当前字节与CRC寄存器异或，指针移向下一字节
        for (i = 8; i > 0; --i)     // 处理当前字节的8个位
        {
            if (crc & 0x80)         // 检查最高位是否为1
                crc = (crc << 1) ^ CRC8_MODE_X8_X2_x1_1;  // 左移后与多项式异或
            else
                crc = (crc << 1);   // 仅左移，不异或
        }
    }

    return (crc);                   // 返回最终CRC8校验值
}
/**
 * @brief CRC16校验计算函数
 * @param pbuf 指向待校验数据缓冲区的指针
 * @param cal_length 待校验数据的长度（字节数）
 * @return 计算得到的CRC16校验值
 * @note 使用CCITT标准多项式0x1021，初始值0xFFFF
 */
uint16_t crc16Calculate(uint8_t * pbuf, int cal_length)
{
    int i, j;                           // 循环计数器
    uint16_t crc16 = 0xffff;           // CRC16初始值（CCITT标准）
    uint16_t polynomial = 0x1021;      // CCITT标准多项式0x1021
    // uint16_t polynomial = 0x8005;    // 美国标准多项式0x8005（备选）
    uint16_t curVal;                   // 当前处理的数据值

    for(i = 0; i < cal_length; i++)    // 逐字节处理输入数据
    {
        curVal = pbuf[i] << 8;         // 将当前字节左移8位放入高字节

        for(j = 0; j < 8; j++)         // 处理当前字节的8个位
        {
            if((crc16 ^ curVal) & 0x8000)  // 检查最高位异或结果
                crc16 = (crc16 << 1) ^ polynomial;  // 左移后与多项式异或
            else
                crc16 <<= 1;           // 仅左移

            curVal <<= 1;              // 数据值左移处理下一位
        }
    }

    return crc16;                      // 返回最终CRC16校验值
}
/**
 * @brief CRC8校验计算主函数
 * @param ptr 指向待校验数据的指针
 * @param len 待校验数据的长度（字节数）
 * @return 计算得到的CRC8校验值
 * @note 
 * - 功能描述：提供CRC8数据校验功能，确保数据传输和存储的完整性
 * - 使用场景：通信协议数据包校验、存储器数据完整性检查
 * - 注意事项：当前实现使用高位优先算法，可选择启用查表法提升性能
 * - CRC计算参考网址：http://www.ip33.com/crc.html
 * - 使用多项式：X^8+X^2+X^1+1
 */
uint8_t Calc_CRC8(uint8_t *ptr, uint16_t len)
{
    uint8_t crc = 0x00;                // CRC初始值

    // 查表法实现（可选，性能更优）
    // while (len--)
    // {
    //     crc = crc_table[crc ^ *ptr++];  // 使用预计算表进行CRC计算
    // }
    
    // 当前使用高位优先算法进行CRC8计算
    crc = crc_high_first(ptr, len);
    return (crc);                      // 返回CRC8校验值
}

/*
 * CRC表生成函数（调试用）
 * 该函数用于生成CRC查找表，提高运行时计算效率
 * 在调试阶段可以启用此函数来生成并验证CRC表的正确性
 */
#if 0
/**
 * @brief 创建CRC查找表
 * @note 调试函数，用于生成256个字节对应的CRC8预计算值
 */
void create_crc_table(void)
{
    unsigned short i;              // 字节值计数器（0-255）
    unsigned char j;               // 当前处理的字节值

    printf("create_crc_table\n");  // 打印函数开始标识
    printf("\n");
    printf("\n");
    
    for (i = 0; i <= 0xFF; i++)    // 遍历所有可能的字节值
    {
        if (0 == (i % 16))         // 每16个值换行显示
            printf("\n");

        j = i & 0xFF;              // 确保j为8位值
        printf("0x%.2x, ", crc_high_first(&j, 1)); // 计算并打印该字节的CRC值
    }
}
#endif
