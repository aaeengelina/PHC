#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { int unused; } I2C_HandleTypeDef;
typedef struct { void *Instance; uint16_t counter; uint32_t arr, ccr[2]; } TIM_HandleTypeDef;
typedef struct { uint16_t output; } GPIO_TypeDef;
typedef struct { volatile unsigned gState; } UART_HandleTypeDef;
extern GPIO_TypeDef test_gpioa, test_gpiob;
#define GPIOA (&test_gpioa)
#define GPIOB (&test_gpiob)
#define GPIO_PIN_0 1U
#define GPIO_PIN_1 2U
#define GPIO_PIN_6 64U
#define GPIO_PIN_7 128U
#define GPIO_PIN_10 1024U
#define GPIO_PIN_12 4096U
#define GPIO_PIN_13 8192U
#define GPIO_PIN_14 16384U
#define GPIO_PIN_15 32768U
#define TIM4 ((void *)4)
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
#define GPIO_PIN_RESET 0U
#define GPIO_PIN_SET 1U
#define I2C_MEMADD_SIZE_8BIT 1U
#define HAL_I2C_STATE_READY 0U
#define HAL_UART_STATE_READY 0U
#define I2C_FLAG_BUSY 1U
#define RESET 0U
extern unsigned mock_bus_busy;
#define __HAL_I2C_GET_FLAG(h, flag) ((void)(h), (void)(flag), mock_bus_busy)
#define __HAL_TIM_SET_COUNTER(h, v) ((h)->counter = (v))
#define __HAL_TIM_GET_COUNTER(h) ((h)->counter)
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->arr)
#define __HAL_TIM_SET_COMPARE(h, ch, v) ((h)->ccr[ch]=(v))
#define __HAL_TIM_GET_COMPARE(h, ch) ((h)->ccr[ch])
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
int HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, unsigned);
unsigned HAL_I2C_GetState(I2C_HandleTypeDef *);
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *, uint16_t, uint16_t, uint16_t, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *, uint16_t, uint16_t, uint16_t, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
#endif
