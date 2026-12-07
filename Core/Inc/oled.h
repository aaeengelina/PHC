#ifndef __OLED_H
#define __OLED_H

#include "main.h"

// SSD1306 的 8 位 I2C 从机地址（7 位地址 0x3C 左移 1 位的结果）
#define OLED_I2C_ADDR  0x78

// SSD1306 控制字节定义
#define OLED_CMD       0x00  // 写入命令的控制字节
#define OLED_DATA      0x40  // 写入显存数据的控制字节

// 基础控制函数
void OLED_Init(void);
void OLED_Clear(void);
void OLED_SetCursor(uint8_t page, uint8_t col);

// 字符与数据展示函数（使用 8x16 字体，屏幕共 4 行：line 取值 0~3，col 取值 0~15）
void OLED_ShowChar(uint8_t line, uint8_t col, char chr);
void OLED_ShowString(uint8_t line, uint8_t col, const char *str);
void OLED_ShowFloat(uint8_t line, uint8_t col, float num, uint8_t decimals);

/* 运行期间使用队列，每次 Process 只发送半个字符。仅在主循环调用。 */
void OLED_QueueString(uint8_t line, uint8_t col, const char *str);
void OLED_QueueFloat(uint8_t line, uint8_t col, float num, uint8_t decimals);
void OLED_Process(void);

#endif
