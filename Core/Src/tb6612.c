#include "tb6612.h"
#include <stdlib.h>


TB6612_Device_t g_tb6612 = {
    .stby_port = GPIOA,
    .stby_pin = GPIO_PIN_10,
    .motor_a = {
        .htim = &htim1,
        .channel = TIM_CHANNEL_1,
        .max_pwm =6800,
        .in1_port = GPIOB,//AIN1
        .in1_pin = GPIO_PIN_12,
        .in2_port = GPIOB,///AIN2
        .in2_pin = GPIO_PIN_13,
        .reverse_direction = 1U, /* MOTOR1: left wheel. */
    },
    .motor_b = {
        .htim = &htim1,
        .channel = TIM_CHANNEL_2,
        .max_pwm = 6800,
        .in1_port = GPIOB,
        .in1_pin = GPIO_PIN_14,
        .in2_port = GPIOB,
        .in2_pin = GPIO_PIN_15,
        .reverse_direction = 0U, /* MOTOR2: right wheel. */
    }
};

/**
 * 
 * @brief  初始化 TB6612 驱动，开启对应 PWM 通道并拉高 STBY
 */
void TB6612_Init(TB6612_Device_t *dev) {
    if (dev == NULL) return;

    /* 启动 PWM 输出 */
    HAL_TIM_PWM_Start(dev->motor_a.htim, dev->motor_a.channel);
    HAL_TIM_PWM_Start(dev->motor_b.htim, dev->motor_b.channel);

    /* 初始占空比置零 */
    __HAL_TIM_SET_COMPARE(dev->motor_a.htim, dev->motor_a.channel, 0);
    __HAL_TIM_SET_COMPARE(dev->motor_b.htim, dev->motor_b.channel, 0);

    /* 退出待机模式 (STBY 置高) */
    TB6612_Enable(dev, 1);
}

/**
 * @brief  使能或进入待机模式
 * @param  enable: 1-正常运行, 0-进入休眠待机 (低功耗)
 */
void TB6612_Enable(TB6612_Device_t *dev, uint8_t enable) {
    if (dev == NULL) return;
    
    if (dev->stby_port != NULL) {
        HAL_GPIO_WritePin(dev->stby_port, dev->stby_pin, 
                          enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

/**
 * @brief  设置指定通道的速度与旋转方向
 * @param  channel: TB6612_MOTOR_A 或 TB6612_MOTOR_B
 * @param  speed: 带符号的速度值 (-max_pwm 到 +max_pwm)。正数为正转，负数为反转
 */
void TB6612_SetSpeed(TB6612_Device_t *dev, TB6612_Channel_t channel, int32_t speed) {
    if (dev == NULL) return;

    TB6612_Motor_t *motor = (channel == TB6612_MOTOR_A) ? &dev->motor_a : &dev->motor_b;

    /* 限幅处理 */
    if (speed > (int32_t)motor->max_pwm) {
        speed = (int32_t)motor->max_pwm;
    } else if (speed < -(int32_t)motor->max_pwm) {
        speed = -(int32_t)motor->max_pwm;
    }

    /* 转向逻辑控制与 PWM 赋值 */
    if (motor->reverse_direction) {
        speed = -speed; /* Clamp first, including when speed is INT32_MIN. */
    }

    if (speed > 0) {
        /* 正转：IN1 = 1, IN2 = 0 */
        HAL_GPIO_WritePin(motor->in1_port, motor->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->in2_port, motor->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, (uint32_t)speed);
    } else if (speed < 0) {
        /* 反转：IN1 = 0, IN2 = 1 */
        HAL_GPIO_WritePin(motor->in1_port, motor->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->in2_port, motor->in2_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, (uint32_t)(-speed));
    } else {
        /* 速度为 0 时制动刹车 */
        TB6612_Stop(dev, channel, TB6612_BRAKE);
    }
}

/**
 * @brief  电机停止运行
 * @param  mode: TB6612_STOP (IN1=0, IN2=0 滑行) 或 TB6612_BRAKE (IN1=1, IN2=1 短路制动)
 */
void TB6612_Stop(TB6612_Device_t *dev, TB6612_Channel_t channel, TB6612_StopMode_t mode) {
    if (dev == NULL) return;

    TB6612_Motor_t *motor = (channel == TB6612_MOTOR_A) ? &dev->motor_a : &dev->motor_b;

    /* PWM 归零 */
    __HAL_TIM_SET_COMPARE(motor->htim, motor->channel, 0);

    if (mode == TB6612_BRAKE) {
        /* 刹车制动：IN1 = 1, IN2 = 1 */
        HAL_GPIO_WritePin(motor->in1_port, motor->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor->in2_port, motor->in2_pin, GPIO_PIN_SET);
    } else {
        /* 高阻滑行：IN1 = IN2 = 0，PWM 必须持续为高（PWM1：CCR = ARR+1）。 */
        HAL_GPIO_WritePin(motor->in1_port, motor->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->in2_port, motor->in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(motor->htim, motor->channel,
                              __HAL_TIM_GET_AUTORELOAD(motor->htim) + 1U);
    }
}
