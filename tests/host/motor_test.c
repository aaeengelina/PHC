#include <assert.h>
#include <stdio.h>
#include "tb6612.h"
TIM_HandleTypeDef htim1={.arr=7199};
GPIO_TypeDef test_gpioa,test_gpiob;
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pin,unsigned state){if(state)p->output|=pin;else p->output&=(uint16_t)~pin;}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,uint32_t ch){(void)t;(void)ch;return HAL_OK;}
int main(void){
 TB6612_Init(&g_tb6612);assert(!htim1.ccr[0]&&!htim1.ccr[1]);assert(test_gpioa.output&GPIO_PIN_10);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_A,INT32_MAX);assert(htim1.ccr[0]==6800);
 assert((test_gpiob.output&(GPIO_PIN_12|GPIO_PIN_13))==GPIO_PIN_13);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_A,INT32_MIN);assert(htim1.ccr[0]==6800);
 assert((test_gpiob.output&(GPIO_PIN_12|GPIO_PIN_13))==GPIO_PIN_12);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_A,0);assert(!htim1.ccr[0]);
 assert((test_gpiob.output&(GPIO_PIN_12|GPIO_PIN_13))==(GPIO_PIN_12|GPIO_PIN_13));
 TB6612_Stop(&g_tb6612,TB6612_MOTOR_A,TB6612_STOP);
 assert(!(test_gpiob.output&(GPIO_PIN_12|GPIO_PIN_13)));assert(htim1.ccr[0]==7200);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_B,-8000);assert(htim1.ccr[1]==6800);
 TB6612_Stop(&g_tb6612,TB6612_MOTOR_B,TB6612_STOP);
 assert(!(test_gpiob.output&(GPIO_PIN_14|GPIO_PIN_15)));assert(htim1.ccr[1]==7200);
 TB6612_Stop(&g_tb6612,TB6612_MOTOR_A,TB6612_BRAKE);
 assert((test_gpiob.output&(GPIO_PIN_12|GPIO_PIN_13))==(GPIO_PIN_12|GPIO_PIN_13));assert(htim1.ccr[0]==0);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_B,123);assert(htim1.ccr[1]==123);
 assert((test_gpiob.output&(GPIO_PIN_14|GPIO_PIN_15))==GPIO_PIN_14);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_B,-123);
 assert(htim1.ccr[1]==123);assert(!(test_gpiob.output&GPIO_PIN_14));assert(test_gpiob.output&GPIO_PIN_15);
 TB6612_SetSpeed(&g_tb6612,TB6612_MOTOR_B,0);assert(!htim1.ccr[1]);
 assert((test_gpiob.output&(GPIO_PIN_14|GPIO_PIN_15))==(GPIO_PIN_14|GPIO_PIN_15));
 puts("PASS: left drive inverted, right drive unchanged; PWM limits, zero, brake and coast");
}
