#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "balance.h"
#include "tb6612.h"
#include "encoder.h"
UART_HandleTypeDef huart3;
TIM_HandleTypeDef htim1;
GPIO_TypeDef test_gpioa, test_gpiob;
TB6612_Device_t g_tb6612 = {
 .stby_port=GPIOA, .stby_pin=GPIO_PIN_10,
 .motor_a={.htim=&htim1,.channel=TIM_CHANNEL_1,.in1_port=GPIOB,.in1_pin=GPIO_PIN_12,
           .in2_port=GPIOB,.in2_pin=GPIO_PIN_13},
 .motor_b={.htim=&htim1,.channel=TIM_CHANNEL_2,.in1_port=GPIOB,.in1_pin=GPIO_PIN_14,
           .in2_port=GPIOB,.in2_pin=GPIO_PIN_15}
};
volatile EncoderStartCounts encoder_left_start,encoder_right_start;
volatile uint32_t encoder_start_rest_rearms;
volatile uint32_t tim4_callback_count;
volatile uint32_t encoder_left_total_count,encoder_right_total_count;
static uint32_t tick,mask;
static unsigned sends,fail_send;
static uint8_t *active_buffer;
static uint16_t active_length;
static char sent_text[704];
int HAL_GPIO_ReadPin(GPIO_TypeDef *port,uint16_t pin){return (port->output&pin)!=0;}
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return mask;}
void __disable_irq(void){mask=1;}
void __set_PRIMASK(uint32_t value){mask=value;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,uint8_t *data,uint16_t len){
 assert(!mask && uart->gState==HAL_UART_STATE_READY && len<sizeof(sent_text));
 if(fail_send)return HAL_ERROR;
 active_buffer=data;active_length=len;memcpy(sent_text,data,len);sent_text[len]=0;
 uart->gState=1;sends++;return HAL_OK;
}
