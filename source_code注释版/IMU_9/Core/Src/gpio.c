/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */
/*
 * 用户自定义包含文件和全局变量定义区域
 * 可在此处添加：
 * - 自定义头文件包含
 * - 全局变量定义
 * - 宏定义等
 */
/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */
/*
 * 用户自定义函数声明和私有函数定义区域
 * 可在此处添加：
 * - 静态函数声明
 * - 私有变量定义
 * - GPIO相关的辅助函数
 */
/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RGB_R_Pin|RGB_G_Pin|RGB_B_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TEST_GPIO_Port, TEST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PCPin PCPin PCPin */
  GPIO_InitStruct.Pin = RGB_R_Pin|RGB_G_Pin|RGB_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PtPin */
  GPIO_InitStruct.Pin = TEST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TEST_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 2 */
/*
 * 用户自定义GPIO相关函数实现区域
 * 可在此处添加：
 * - GPIO控制函数实现
 * - LED控制函数（如RGB_LED_Control、TEST_Pin_Toggle等）
 * - 按键检测函数
 * - 其他GPIO相关的自定义功能函数
 * 
 * 示例：
 * void RGB_LED_Control(uint8_t red, uint8_t green, uint8_t blue) {
 *     HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
 *     HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
 *     HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, blue ? GPIO_PIN_SET : GPIO_PIN_RESET);
 * }
 * 
 * void TEST_Pin_Toggle(void) {
 *     HAL_GPIO_TogglePin(TEST_GPIO_Port, TEST_Pin);
 * }
 */
/* USER CODE END 2 */
