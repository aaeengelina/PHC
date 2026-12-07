#include "oled.h"
#include "stm32f1xx_hal.h"
#include <stdio.h>

/* 
 * 8x16 ASCII 点阵字库引用说明：
 * 实际工程中请包含完整的 95 字符标准 ASCII 字库头文件（如 #include "oledfont.h"）。
 * 取模规则：阴码、列行式、逆向输出（低位在前），每个字符占 16 字节（上半部分 8 字节，下半部分 8 字节）。
 * 下面提供核心字符取模结构示意，完整数组可通过 PCtoLCD2002 生成或直接引入通用字库数组。
 */
extern const uint8_t OLED_F8x16[][16];

typedef struct {
    char text[17];
    uint8_t column;
    uint8_t length;
    uint8_t offset;
    uint8_t half;
    uint8_t pending;
} OLED_PendingLine;

static OLED_PendingLine pending_lines[4];
static uint8_t next_line = 0;
static uint8_t background_enabled = 1;

// 内部底层函数：向 OLED 写入 1 字节命令
static void OLED_WriteCommand(uint8_t cmd) {
    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, OLED_CMD, I2C_MEMADD_SIZE_8BIT, &cmd, 1, 100);
}

// 内部底层函数：向 OLED 连续写入多字节显存数据
static void OLED_WriteDataBurst(const uint8_t *data, uint16_t len) {
    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, OLED_DATA, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 100);
}

// 设置显存寻址光标位置 (page: 页地址 0~7; col: 列像素 0~127)
void OLED_SetCursor(uint8_t page, uint8_t col) {
    OLED_WriteCommand(0xB0 | (page & 0x07));        // 设置页地址 (0~7)
    OLED_WriteCommand(0x10 | ((col & 0xF0) >> 4));  // 设置列地址高 4 位
    OLED_WriteCommand(0x00 | (col & 0x0F));         // 设置列地址低 4 位
}

// 清空整个屏幕（填充 0x00）
void OLED_Clear(void) {
    uint8_t empty_row[128] = {0};
    for (uint8_t page = 0; page < 8; page++) {
        OLED_SetCursor(page, 0);
        OLED_WriteDataBurst(empty_row, 128);
    }
}

// OLED 初始化序列（标准 SSD1306 电荷泵与扫描配置）
void OLED_Init(void) {
    HAL_Delay(50); // 上电延时，等待 OLED 电源稳定

    OLED_WriteCommand(0xAE); // 关闭显示
    OLED_WriteCommand(0xD5); // 设置时钟分频因子
    OLED_WriteCommand(0x80);
    OLED_WriteCommand(0xA8); // 设置多路复用率 (1 to 64)
    OLED_WriteCommand(0x3F);
    OLED_WriteCommand(0xD3); // 设置显示偏移
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(0x40); // 设置显示起始行
    OLED_WriteCommand(0xA1); // 左右方向正常 (0xA0 为左右反置)
    OLED_WriteCommand(0xC8); // 上下方向正常 (0xC0 为上下反置)
    OLED_WriteCommand(0xDA); // 设置 COM 引脚硬件配置
    OLED_WriteCommand(0x12);
    OLED_WriteCommand(0x81); // 设置对比度控制
    OLED_WriteCommand(0xCF);
    OLED_WriteCommand(0xD9); // 设置预充电周期
    OLED_WriteCommand(0xF1);
    OLED_WriteCommand(0xDB); // 设置 VCOMH 取消选择级别
    OLED_WriteCommand(0x30);
    OLED_WriteCommand(0xA4); // 开启全局显示
    OLED_WriteCommand(0xA6); // 设置正常显示（非反色）
    OLED_WriteCommand(0x8D); // 设置电荷泵
    OLED_WriteCommand(0x14); // 开启电荷泵
    OLED_WriteCommand(0xAF); // 开启 OLED 显示

    OLED_Clear();
}

// 在指定行列显示单个 8x16 字符 (line: 0~3, col: 0~15)
void OLED_ShowChar(uint8_t line, uint8_t col, char chr) {
    if (line > 3 || col > 15) return;
    if (chr < ' ' || chr > '~') return;
    uint8_t idx = chr - ' '; // 计算相对于空格字符(ASCII 32)的偏移量
    uint8_t upper[8] = {0};
    uint8_t lower[8] = {0};

    /* The font stores row bitmaps; SSD1306 page writes need column bytes. */
    for (uint8_t x = 0; x < 8; x++) {
        for (uint8_t y = 0; y < 8; y++) {
            if (OLED_F8x16[idx][y] & (uint8_t)(0x80U >> x)) {
                upper[x] |= (uint8_t)(1U << y);
            }
            if (OLED_F8x16[idx][y + 8] & (uint8_t)(0x80U >> x)) {
                lower[x] |= (uint8_t)(1U << y);
            }
        }
    }
    
    // 绘制字符上半部分 (占 1 页，宽 8 像素)
    OLED_SetCursor(line * 2, col * 8);
    OLED_WriteDataBurst(upper, 8);
    
    // 绘制字符下半部分 (占下 1 页，宽 8 像素)
    OLED_SetCursor(line * 2 + 1, col * 8);
    OLED_WriteDataBurst(lower, 8);
}

// 显示字符串
void OLED_ShowString(uint8_t line, uint8_t col, const char *str) {
    uint8_t i = 0;
    while (str[i] != '\0') {
        if (col + i > 15) break; // 超出当前行宽度则截断
        OLED_ShowChar(line, col + i, str[i]);
        i++;
    }
}

// 格式化显示浮点数（适合显示角速度、加速度和温度）
void OLED_ShowFloat(uint8_t line, uint8_t col, float num, uint8_t decimals) {
    char buf[17];
    // 使用 snprintf 将浮点数转为带符号的固定宽度字符串，尾部补空格覆盖旧数据残影
    snprintf(buf, sizeof(buf), "%+7.*f  ", decimals, num);
    OLED_ShowString(line, col, buf);
}

void OLED_QueueString(uint8_t line, uint8_t col, const char *str)
{
    if (!background_enabled || line > 3U || col > 15U || str == NULL ||
        pending_lines[line].pending)
    {
        return; /* 正在显示的一行完成后再接受新值，避免半行被改写。 */
    }
    OLED_PendingLine *job = &pending_lines[line];
    uint8_t length = 0;
    while (length < 16U - col && str[length] != '\0')
    {
        job->text[length] = str[length];
        length++;
    }
    job->text[length] = '\0';
    job->length = length;
    job->column = col;
    job->offset = 0;
    job->half = 0;
    job->pending = length != 0U;
}

void OLED_QueueFloat(uint8_t line, uint8_t col, float num, uint8_t decimals)
{
    char buf[17];
    snprintf(buf, sizeof(buf), "%+7.*f  ", decimals, num);
    OLED_QueueString(line, col, buf);
}

void OLED_Process(void)
{
    if (!background_enabled || HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY ||
        __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET)
    {
        return; /* 不进入 HAL 内部最长 25ms 的总线 BUSY 等待。 */
    }

    for (uint8_t scan = 0; scan < 4U; scan++)
    {
        uint8_t line = (next_line + scan) % 4U;
        OLED_PendingLine *job = &pending_lines[line];
        if (!job->pending)
        {
            continue;
        }

        uint8_t column = (job->column + job->offset) * 8U;
        uint8_t commands[3] = {
            0xB0U | (line * 2U + job->half),
            0x10U | (column >> 4), column & 0x0FU
        };
        uint8_t pixels[8] = {0};
        uint8_t glyph = (uint8_t)job->text[job->offset] - ' ';
        if (glyph < 95U)
        {
            for (uint8_t x = 0; x < 8U; x++)
            {
                for (uint8_t y = 0; y < 8U; y++)
                {
                    if (OLED_F8x16[glyph][job->half * 8U + y] & (0x80U >> x))
                    {
                        pixels[x] |= 1U << y;
                    }
                }
            }
        }

        /* 每次仅两次短传输；失败后关闭后台刷新，避免反复拖延采样。 */
        if (HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, OLED_CMD,
                I2C_MEMADD_SIZE_8BIT, commands, sizeof(commands), 1U) != HAL_OK ||
            HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, OLED_DATA,
                I2C_MEMADD_SIZE_8BIT, pixels, sizeof(pixels), 1U) != HAL_OK)
        {
            background_enabled = 0;
            return;
        }

        job->half++;
        if (job->half == 2U)
        {
            job->half = 0;
            job->offset++;
            if (job->offset >= job->length)
            {
                job->pending = 0;
            }
        }
        next_line = (line + 1U) % 4U;
        return;
    }
}
