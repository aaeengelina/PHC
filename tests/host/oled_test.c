#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "oled.h"
I2C_HandleTypeDef hi2c1;
unsigned mock_bus_busy;
static unsigned bus_state, transfers, fail_at, page, column;
static unsigned one_count,nine_count;
static uint8_t framebuffer[8][128];
static const uint8_t one_pixels[8]={0x00,0x40,0x42,0x7F,0x7F,0x40,0x40,0x00};
static const uint8_t nine_pixels[8]={0x00,0x06,0x4F,0x49,0x69,0x3F,0x1E,0x00};
static const uint8_t minus_pixels[8]={0,8,8,8,8,8,8,0};
static const uint8_t blank_pixels[8]={0};
void HAL_Delay(uint32_t t){(void)t;assert(!"Background display must not delay");}
unsigned HAL_I2C_GetState(I2C_HandleTypeDef *bus){(void)bus;return bus_state;}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus,uint16_t addr,uint16_t reg,
 uint16_t as,uint8_t *data,uint16_t size,uint32_t timeout){
 (void)bus;assert(!mock_bus_busy && bus_state==HAL_I2C_STATE_READY);
 assert(addr==OLED_I2C_ADDR && as==I2C_MEMADD_SIZE_8BIT && timeout==1);
 transfers++;
 if(transfers==fail_at)return HAL_ERROR;
 if(reg==OLED_CMD){
  assert(size==3);assert((data[0]&0xF8)==0xB0);assert((data[1]&0xF0)==0x10);
  page=data[0]&7;column=((data[1]&15)<<4)|(data[2]&15);
 }else{
  assert(reg==OLED_DATA && size==8);
  assert(page<8 && column<=120);
  memcpy(&framebuffer[page][column],data,size);
  if(page==0 && column==64){
   if(!memcmp(data,one_pixels,size))one_count++;
   if(!memcmp(data,nine_pixels,size))nine_count++;
  }
 }
 return HAL_OK;
}
int main(int argc,char **argv){
 if(argc>1){
  fail_at=(unsigned)atoi(argv[1]);
  OLED_QueueFloat(0,4,1.2f,1);
  OLED_Process();assert(transfers==fail_at);
  for(int n=0;n<100;n++){OLED_QueueFloat(1,4,2.0f,1);OLED_Process();}
  assert(transfers==fail_at);puts("PASS: OLED stops background traffic after a transfer failure");return 0;
 }
 OLED_QueueFloat(4,0,0,1);OLED_QueueFloat(0,16,0,1);OLED_Process();assert(!transfers);
 for(unsigned line=0;line<4;line++)OLED_QueueFloat(line,4,1.2f,1);
 OLED_QueueFloat(0,4,9.9f,1); /* Pending text must not be overwritten. */
 mock_bus_busy=1;OLED_Process();assert(!transfers);mock_bus_busy=0;
 bus_state=1;OLED_Process();assert(!transfers);bus_state=0;
 for(int n=0;n<72;n++){
  unsigned before=transfers;OLED_Process();assert(transfers-before==2);
 }
 assert(transfers==144 && one_count==1 && !nine_count);
 OLED_Process();assert(transfers==144);
 OLED_QueueFloat(0,4,9.9f,1);
 for(int n=0;n<18;n++){OLED_Process();}
 assert(nine_count==1);
 unsigned before=transfers;
 OLED_QueueFloat(0,15,1.2f,1); /* Right edge: display only one character. */
 OLED_Process();OLED_Process();OLED_Process();assert(transfers-before==4);
 char text[] = "1";
 before=transfers;
 OLED_QueueString(0,8,text);
 text[0]='9'; /* Queued display must use its own copy. */
 OLED_QueueString(0,8,"9"); /* A pending string must not be overwritten. */
 OLED_Process();OLED_Process();OLED_Process();
 assert(transfers-before==4 && one_count==2 && nine_count==1);
 OLED_QueueString(0,8,"");OLED_Process();assert(transfers-before==4);
 /* Exercise the production font, not a mock that hides missing glyphs. */
 memset(framebuffer,0,sizeof(framebuffer));
 const char label[]="Pitch (deg)";
 OLED_QueueString(0,2,label);
 for(unsigned n=0;n<2U*(sizeof(label)-1U);n++)OLED_Process();
 for(unsigned n=0;n<sizeof(label)-1U;n++){
  int filled=memcmp(&framebuffer[0][(n+2U)*8U],blank_pixels,8)!=0;
  assert(filled==(label[n]!=' '));
 }
 const char placeholder[]="  --.--  ";
 OLED_QueueString(1,3,placeholder);
 for(unsigned n=0;n<2U*(sizeof(placeholder)-1U);n++)OLED_Process();
 for(unsigned ch=0;ch<sizeof(placeholder)-1U;ch++){
  const uint8_t *pixels=&framebuffer[2][(ch+3U)*8U];
  if(placeholder[ch]=='-')assert(!memcmp(pixels,minus_pixels,8));
  if(placeholder[ch]=='.')assert(memcmp(pixels,blank_pixels,8)!=0);
 }
 puts("PASS: OLED bounded refresh, queue, clipping and real angle label/placeholder glyphs");
}
