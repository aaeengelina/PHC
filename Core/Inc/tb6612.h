#ifndef __TB6612_H
#define __TB6612_H


#include "main.h"

/* 电机通道枚举（枚举的后面一个是前面一个+1） */
typedef enum {
    TB6612_MOTOR_A = 0,
    TB6612_MOTOR_B
} TB6612_Channel_t;

/* 电机运行状态 */
typedef enum {
    TB6612_STOP = 0,      /* 自由滑行停止 */
    TB6612_BRAKE          /* 刹车制动 值为1*/
} TB6612_StopMode_t;

/* 电机硬件配置结构体 */
typedef struct {
    /* PWM 定时器及通道 */
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    uint32_t max_pwm;      /* 定时器 ARR 计数值，用于限幅 */

    /* 方向引脚 IN1 / IN2 */
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    uint8_t reverse_direction; /* Invert logical drive direction for this wheel. */
} TB6612_Motor_t;

/* 驱动器全局句柄 (管理待机引脚及双通道) */
typedef struct {
    GPIO_TypeDef *stby_port;
    uint16_t stby_pin;
    TB6612_Motor_t motor_a;
    TB6612_Motor_t motor_b;
} TB6612_Device_t;


/* API 接口 */
void TB6612_Init(TB6612_Device_t *dev);
void TB6612_Enable(TB6612_Device_t *dev, uint8_t enable);
void TB6612_SetSpeed(TB6612_Device_t *dev, TB6612_Channel_t channel, int32_t speed);
void TB6612_Stop(TB6612_Device_t *dev, TB6612_Channel_t channel, TB6612_StopMode_t mode);
extern TB6612_Device_t g_tb6612; /* 全局驱动器句柄，用户可直接使用 */
#endif /* __TB6612_H */