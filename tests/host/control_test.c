#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "mpu6050.h"
#include "balance.h"
#include "encoder.h"
#include "tb6612.h"
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim1, htim2, htim3, htim4={.Instance=TIM4};
GPIO_TypeDef test_gpioa, test_gpiob;
TB6612_Device_t g_tb6612;
static uint32_t tick, irq_mask;
static int calibrating, cal_mode, cal_reads, read_fail, inject_before_publish;
static uint8_t who_am_i=0x68, write_fail_reg, dlpf_written, div_written;
static uint8_t accel_dlpf_written = 0xFF, standby_written = 0xFF;
static HAL_StatusTypeDef read_status=HAL_ERROR;
static int16_t accel_x=-1638, accel_y=0, accel_z=16384, gyro_x=131, gyro_y=131, gyro_z;
static int32_t pwm[2];
static unsigned speed_calls;
static MPU6050_ControlSample old_sample;
static void near(float a,float b){assert(fabsf(a-b)<0.0002f);}
uint32_t __get_PRIMASK(void){return irq_mask;}
void __disable_irq(void){irq_mask=1;}
void __set_PRIMASK(uint32_t value){irq_mask=value;}
uint32_t HAL_GetTick(void){
 if(inject_before_publish){
  inject_before_publish=0; assert(irq_mask==0);
  MPU6050_ControlSample s=MPU6050_GetControlSample();
  near(s.pitch_deg,old_sample.pitch_deg); near(s.roll_deg,old_sample.roll_deg); near(s.gyro_dps,old_sample.gyro_dps);
  assert(s.sample_tick==old_sample.sample_tick);
  HAL_TIM_PeriodElapsedCallback(&htim4);
  BalanceTelemetry_t t=Balance_GetTelemetry();
  near(t.pitch_deg,old_sample.pitch_deg); near(t.roll_deg,old_sample.roll_deg); near(t.gyro_dps,old_sample.gyro_dps);
  near(t.accel_pitch_deg,old_sample.accel_pitch_deg);
 }
 return tick;
}
void HAL_Delay(uint32_t ms){assert(!irq_mask);tick+=ms;}
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *b){(void)b;return 4U;}
int HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t pin){(void)p;(void)pin;return 0;}
static int gz_probe_mock, gz_probe_reads;
static void put16(uint8_t *p,int16_t v){p[0]=(uint16_t)v>>8;p[1]=(uint8_t)v;}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *b,uint16_t a,uint16_t reg,
 uint16_t as,uint8_t *d,uint16_t n,uint32_t timeout){
 (void)b;(void)a;(void)as;(void)timeout;assert(!irq_mask);
 if(read_fail)return read_status;
 memset(d,0,n);
 if(gz_probe_mock){
  unsigned idx=(unsigned)gz_probe_reads++;
  assert(idx<=2);
  if(idx==1){assert(reg==ACCEL_XOUT_H_REG && n==15);d[12]=0xF3;d[13]=0xAE;d[14]=0xAE;}
  else {assert(reg==0x48 && n==1);d[0]=0xAE;}
  if(gz_probe_mock==2 && idx==2)return HAL_TIMEOUT;
  return HAL_OK;
 }
 if(reg==WHO_AM_I_REG){d[0]=who_am_i;return HAL_OK;}
 assert(reg==ACCEL_XOUT_H_REG && n==15);
 if(calibrating){
  cal_reads++;
  if(cal_mode==1 || (cal_mode==2 && cal_reads<=100) ||
     (cal_mode==3 && cal_reads<=101) || (cal_mode==4 && cal_reads>1))return HAL_ERROR;
  put16(d+4,(cal_mode==9 || (cal_mode==12 && cal_reads==10))?0:16384);
  if(cal_mode==11)put16(d+4,32767);
  put16(d+8,(cal_reads&1)?-65:-66);
  if(cal_mode==5)put16(d+8,262);
  if(cal_mode==6)put16(d+8,(cal_reads&1)?-131:131);
  if(cal_mode==7)put16(d+2,(cal_reads&1)?-1638:1638);
  if(cal_mode==8)put16(d+12,(cal_reads&1)?-131:131);
  if(cal_mode==10)put16(d+8,4000);
  if(cal_mode==13)put16(d+12,0x0081);
 }else{put16(d,accel_x);put16(d+2,accel_y);put16(d+4,accel_z);put16(d+8,gyro_x);put16(d+10,gyro_y);put16(d+12,gyro_z);}
 put16(d + 6, -3400);
 d[n-1]=d[n-2]; /* Observed duplicate final byte, now outside the data payload. */
 return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *b,uint16_t a,uint16_t r,
 uint16_t as,uint8_t *d,uint16_t n,uint32_t t){
 (void)b;(void)a;(void)as;(void)t;assert(!irq_mask && n==1);
 if(r==write_fail_reg)return HAL_ERROR;
 if(r==MPU6050_CONFIG_REG)dlpf_written=*d;
 if(r==SMPLRT_DIV_REG)div_written=*d;
 if(r==0x1D)accel_dlpf_written=*d;
 if(r==0x6C)standby_written=*d;
 return HAL_OK;
}
void TB6612_SetSpeed(TB6612_Device_t *d,TB6612_Channel_t ch,int32_t value){(void)d;pwm[ch]=value;speed_calls++;}
void TB6612_Stop(TB6612_Device_t *d,TB6612_Channel_t ch,TB6612_StopMode_t m){(void)d;assert(m==TB6612_BRAKE);pwm[ch]=0;}
void TB6612_Enable(TB6612_Device_t *d,uint8_t e){(void)d;assert(e==1);}
static HAL_StatusTypeDef calibrate(int mode){calibrating=1;cal_mode=mode;cal_reads=0;
 HAL_StatusTypeDef s=MPU6050_CalibrateGyro();calibrating=0;return s;}
static MPU6050_StartupDiagnostic expect_reason(const char *reason){
 MPU6050_StartupDiagnostic d=MPU6050_GetStartupDiagnostic();
 assert(strcmp(d.reason,reason)==0);return d;}
static void test_start_pose(void)
{
 BalanceStartHold hold = {0};
 MPU6050_ControlSample s = {.valid = 1, .pitch_deg = -10.38f};
 uint32_t tick_ms = UINT32_MAX - 600U;
 for (unsigned i = 0; i < 40; ++i) {
  s.sample_tick = tick_ms;
  assert(Balance_CheckStartPose(&hold, &s, tick_ms, 13.50f) == HAL_BUSY);
  tick_ms += 10;
 }
 s.pitch_deg = 13.5f;
 for (unsigned i = 0; i < 15; ++i) {
  s.sample_tick = tick_ms;
  assert(Balance_CheckStartPose(&hold, &s, tick_ms, 13.50f) == HAL_BUSY);
  tick_ms += 10;
 }
 /* Crossing the window quickly or drifting outside breaks the hold. */
 s.sample_tick = tick_ms;
 s.gyro_dps = 6.0f;
 assert(Balance_CheckStartPose(&hold, &s, tick_ms, 13.50f) == HAL_BUSY && !hold.tracking);
 s.gyro_dps = 0;
 s.pitch_deg = 9.0f;
 assert(Balance_CheckStartPose(&hold, &s, tick_ms, 13.50f) == HAL_BUSY && !hold.tracking);
 s.pitch_deg = 13.5f;
 s.sample_tick = tick_ms;
 assert(Balance_CheckStartPose(&hold, &s, tick_ms, 13.50f) == HAL_BUSY);
 tick_ms += 30; /* Gap restarts the timer; the new window crosses tick wrap. */
 for (unsigned i = 0; i <= 20; ++i) {
  s.sample_tick = tick_ms;
  assert(Balance_CheckStartPose(&hold, &s, tick_ms, 13.50f) == (i == 20 ? HAL_OK : HAL_BUSY));
  tick_ms += 10;
 }
 assert(Balance_CheckStartPose(&hold, &s, s.sample_tick + 51U, 13.50f) == HAL_ERROR);
 s.roll_deg = 26.0f;
 assert(Balance_CheckStartPose(&hold, &s, s.sample_tick, 13.50f) == HAL_ERROR);
 s.roll_deg = 0; s.pitch_deg = -26.0f;
 assert(Balance_CheckStartPose(&hold, &s, s.sample_tick, 13.50f) == HAL_ERROR);
 s.pitch_deg = 13.5f; s.valid = 0;
 assert(Balance_CheckStartPose(&hold, &s, s.sample_tick, 13.50f) == HAL_ERROR);
 puts("PASS: wait on stand, reject motion, arm after continuous fresh samples, preserve startup faults");
}
static void quiet_reseed(void){
 for(unsigned i=0;i<20;i++){
   tick+=10;assert(MPU6050_ReadData()==HAL_BUSY);assert(!MPU6050_GetControlSample().valid);
 }
 tick+=10;assert(MPU6050_ReadData()==HAL_OK);
}
#ifdef PHC_BENCH_A
static void bench_tick(void)
{
    tick += 10;
    assert(MPU6050_ReadData() == HAL_OK);
    HAL_TIM_PeriodElapsedCallback(&htim4);
}

static void test_motor_bench(void)
{
    static const int steps[] = {450, 700, 1000, 1400, -450, -700, -1000, -1400};
    assert(MPU6050_Init() == HAL_OK);
    assert(calibrate(0) == HAL_OK);
    Encoder_Speed_Init();
    g_bal.upright.flag = 1;
    for (unsigned n = 0; n < 200; ++n) {
        bench_tick();
        assert(pwm[0] == 0 && pwm[1] == 0);
    }
    for (unsigned stage = 0; stage < sizeof(steps) / sizeof(steps[0]); ++stage) {
        for (unsigned n = 0; n < 150; ++n) {
            /* Wheel feedback must not change the test command. */
            htim2.counter += 100;
            bench_tick();
            assert(pwm[0] == (n < 50 ? steps[stage] : 0));
            assert(g_bal.u_theta == pwm[0] && pwm[1] == 0 && g_bal.upright.flag);
        }
    }
    for (unsigned n = 0; n < 200; ++n) {
        bench_tick();
        assert(!g_bal.upright.flag && !pwm[0] && !pwm[1]);
    }
    assert(g_bal.stop_reason == BALANCE_STOP_DISABLED);

    Encoder_Speed_Init();
    g_bal.stop_reason = BALANCE_STOP_NONE;
    g_bal.upright.flag = 1;
    for (unsigned n = 0; n <= 200; ++n) bench_tick();
    assert(pwm[0] == 450);
    tick += MPU6050_CONTROL_TIMEOUT_MS + 1U;
    HAL_TIM_PeriodElapsedCallback(&htim4);
    assert(!pwm[0] && !pwm[1] && g_bal.stop_reason == BALANCE_STOP_IMU_TIMEOUT);
    bench_tick();
    assert(!g_bal.upright.flag && !pwm[0] && !pwm[1]);
    puts("PASS: A-only fixed PWM, both polarities, timing, latched completion and live timeout");
}
#endif

int main(int argc, char **argv){
 test_start_pose();
#ifdef PHC_BENCH_A
 test_motor_bench();
 return 0;
#endif
 const int is_mpu6500 = argc == 2 && strcmp(argv[1], "6500") == 0;
 const uint8_t expected_id = is_mpu6500 ? 0x70 : 0x68;
 MPU6050_GZProbe z={0};gz_probe_mock=1;
 assert(MPU6050_ReadGZProbe(&z)==HAL_OK && gz_probe_reads==3);
 assert(z.lo_before==0xAE && z.lo_after==0xAE && z.burst_hi==0xF3 && z.burst_lo==0xAE);
 gz_probe_mock=2;gz_probe_reads=0;z.burst_hi=0xCD;
 assert(MPU6050_ReadGZProbe(&z)==HAL_TIMEOUT && z.burst_hi==0xCD);
 gz_probe_mock=0;
 Encoder_Speed_Init();
 uint32_t slot=UINT32_MAX;
 htim4.counter=69;assert(!Encoder_ClaimIMUSlot(&slot));
 htim4.counter=70;assert(Encoder_ClaimIMUSlot(&slot));
 htim4.counter=99;assert(!Encoder_ClaimIMUSlot(&slot));
 tim4_callback_count++;htim4.counter=0;assert(!Encoder_ClaimIMUSlot(&slot));
 htim4.counter=71;assert(Encoder_ClaimIMUSlot(&slot));
 Encoder_Speed_Init();
 g_bal.upright.kp=BALANCE_UPRIGHT_KP_DEFAULT;
 g_bal.upright.kd=BALANCE_UPRIGHT_KD_DEFAULT;
 g_bal.upright.flag=1;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag);
 assert(tim4_callback_count==1 && g_bal.stop_reason==BALANCE_STOP_IMU_INVALID);
 BalanceTripDrive_t startup_trip=Balance_GetTelemetry().trip_drive;
 assert(startup_trip.tick_ms==tick && startup_trip.window_ms==0);
 assert(startup_trip.prev_pwm_cmd==0 && startup_trip.left_delta==0 && startup_trip.right_delta==0);
 g_bal.stop_reason=BALANCE_STOP_NONE; /* Simulate a fresh, armed startup. */
 read_fail=1;read_status=HAL_TIMEOUT;
 assert(MPU6050_Init()==HAL_ERROR);
 MPU6050_StartupDiagnostic d=expect_reason("who_am_i_read");
 assert(d.hal_status==HAL_TIMEOUT && d.i2c_error==4U && d.reg==WHO_AM_I_REG && d.who_am_i==0xFF);
 read_fail=0;read_status=HAL_ERROR;who_am_i=0x71;
 assert(MPU6050_Init()==HAL_ERROR);d=expect_reason("who_am_i_mismatch");
 assert(d.hal_status==HAL_OK && d.who_am_i==0x71 && d.reg==WHO_AM_I_REG);
 assert(strcmp(MPU6050_ModelName(), "IMU") == 0);
 who_am_i=expected_id;
 if (is_mpu6500) {
  write_fail_reg = 0x6C;
  assert(MPU6050_Init() == HAL_ERROR && expect_reason("register_write").reg == 0x6C);
  write_fail_reg = 0x1D;
  assert(MPU6050_Init() == HAL_ERROR && expect_reason("register_write").reg == 0x1D);
 }
 const uint8_t init_regs[]={PWR_MGMT_1_REG,MPU6050_CONFIG_REG,SMPLRT_DIV_REG,ACCEL_CONFIG_REG,GYRO_CONFIG_REG};
 for(unsigned i=0;i<sizeof(init_regs)/sizeof(init_regs[0]);i++){
  write_fail_reg=init_regs[i];assert(MPU6050_Init()==HAL_ERROR);
  d=expect_reason("register_write");assert(d.reg==write_fail_reg && d.i2c_error==4U);
 }
 dlpf_written=div_written=accel_dlpf_written=standby_written=0xFF;
 write_fail_reg=0;assert(MPU6050_Init()==HAL_OK);expect_reason("ok");
 assert(dlpf_written==0x02 && div_written==0x01);
 assert(accel_dlpf_written == (is_mpu6500 ? 0x02 : 0xFF));
 assert(standby_written == (is_mpu6500 ? 0x00 : 0xFF));
 assert(strcmp(MPU6050_ModelName(), is_mpu6500 ? "MPU6500" : "MPU6050") == 0);
 assert(calibrate(13)==HAL_OK);near(gyro_bias[2],129.0f/131.0f);
 gyro_z=-127;tick+=10;assert(MPU6050_ReadData()==HAL_OK);
 assert(MPU6050_GetControlSample().raw6.gz==-127);near(MyData.Gyro_Z,-127.0f/131.0f);gyro_z=0;
 assert(calibrate(0)==HAL_OK);near(gyro_bias[0],-.5f);
 assert(calibrate(1)==HAL_ERROR);near(gyro_bias[0],-.5f);
 d=expect_reason("too_few_samples");assert(d.sample_count==0 && d.hal_status==HAL_ERROR && d.i2c_error==4U);
 assert(d.attempts==1000 && d.read_failures==1000 && d.elapsed_ms==1050);
 assert(calibrate(2)==HAL_OK);near(gyro_bias[0],-.5f); /* 900 valid. */
 d=expect_reason("ok");assert(d.sample_count==900 && d.read_failures==100 && d.hal_status==HAL_ERROR);
 near(d.gyro_mean_dps[0],-.5f);assert(d.gyro_stddev_dps[0]>0 && d.gyro_stddev_dps[0]<.25f);
 assert(calibrate(3)==HAL_ERROR); /* 899 valid. */
 d=expect_reason("too_few_samples");assert(d.sample_count==899 && d.read_failures==101);near(d.limit,900);
 assert(calibrate(4)==HAL_ERROR); /* One valid. */
 d=expect_reason("too_few_samples");assert(d.sample_count==1);near(d.gyro_stddev_dps[0],0);
 assert(calibrate(5)==HAL_OK);near(gyro_bias[0],2.0f); /* Stable non-zero bias. */
 assert(calibrate(6)==HAL_ERROR);near(gyro_bias[0],2.0f);
 d=expect_reason("gyro_stddev_dps");assert(d.axis=='X');near(d.limit,.25f);assert(d.value>d.limit);
 assert(d.sample_count==1000 && d.read_failures==0 && d.hal_status==HAL_OK && d.i2c_error==0);
 assert(calibrate(7)==HAL_ERROR);
 d=expect_reason("accel_stddev_g");assert(d.axis=='Y');near(d.limit,.02f);assert(d.value>d.limit);
 assert(calibrate(8)==HAL_ERROR);
 d=expect_reason("gyro_stddev_dps");assert(d.axis=='Z');assert(d.gyro_stddev_dps[2]>.25f);
 assert(calibrate(9)==HAL_ERROR);
 d=expect_reason("accel_norm_g");near(d.value,0);near(d.limit,.8f);
 assert(d.attempts==1 && d.sample_count==0 && d.elapsed_ms==51);
 assert(calibrate(10)==HAL_ERROR);
 d=expect_reason("gyro_bias_dps");assert(d.axis=='X');near(d.limit,25);assert(d.value>d.limit);
 assert(calibrate(11)==HAL_ERROR);d=expect_reason("accel_norm_g");
 near(d.limit,1.2f);assert(d.value>1.2f);near(d.last_accel_g[2],32767.0f/16384.0f);
 assert(calibrate(12)==HAL_ERROR);d=expect_reason("accel_norm_g");
 assert(d.attempts==10 && d.sample_count==9 && d.elapsed_ms==60);
 near(d.last_accel_norm_g,0);near(gyro_bias[0],2.0f);assert(d.gyro_stddev_dps[0]>0);
 assert(calibrate(0)==HAL_OK);
 d=expect_reason("ok");assert(d.sample_count==1000 && d.hal_status==HAL_OK && d.i2c_error==0U && d.who_am_i==expected_id);
 assert(d.attempts==1000 && d.read_failures==0 && d.elapsed_ms==1050);
 near(d.last_accel_norm_g,1.0f);near(d.gyro_mean_dps[0],-.5f);near(d.accel_stddev_g[2],0);
 tick=10000;assert(MPU6050_ReadData()==HAL_OK);
 near(MyData.Temp, is_mpu6500 ? 21.0f - 3400.0f / 333.87f : 26.53f);
 old_sample=MPU6050_GetControlSample();assert(old_sample.valid);
 near(old_sample.pitch_deg,atan2f(1638.0f,16384.0f)*57.29577951308232f);
 assert(old_sample.raw6.present && old_sample.raw6.tick_ms==tick && old_sample.raw6.ax==-1638 && old_sample.raw6.az==16384 && old_sample.raw6.gx==131 && old_sample.raw6.gy==131);
 near(old_sample.gyro_dps,1.0f);near(old_sample.roll_deg,0.0f);
 irq_mask=1;MPU6050_GetControlSample();Balance_GetTelemetry();assert(irq_mask==1);irq_mask=0;
 g_bal.upright.flag=1;HAL_TIM_PeriodElapsedCallback(&htim4);
 BalanceTelemetry_t t=Balance_GetTelemetry();near(t.pitch_deg,old_sample.pitch_deg);
 near(t.pwm_cmd,(float)pwm[0]);assert(t.run);
 assert(pwm[0]>0 && pwm[1]==pwm[0]);
 near(t.p_term,-(BALANCE_UPRIGHT_KP_DEFAULT*11.0f)*old_sample.pitch_deg);
 near(t.d_term,-(BALANCE_UPRIGHT_KD_DEFAULT*11.0f)*old_sample.gyro_dps);
 pitch=-88;MyData.Gyro_X=999;HAL_TIM_PeriodElapsedCallback(&htim4);
 t=Balance_GetTelemetry();near(t.pitch_deg,old_sample.pitch_deg);
 pitch=old_sample.pitch_deg;tick+=10;accel_x=-1200;gyro_x=131;gyro_y=262;inject_before_publish=1;
 assert(MPU6050_ReadData()==HAL_OK);
 MPU6050_ControlSample s=MPU6050_GetControlSample();near(s.gyro_dps,2.0f);
 const float pitch_accel_weight=.010f/(.750f+.010f);
 const float pitch_pred=old_sample.pitch_deg+.020f;
 near(s.accel_pitch_deg,atan2f(1200.0f,16384.0f)*57.29577951308232f);
 near(s.pitch_deg,pitch_pred+pitch_accel_weight*(s.accel_pitch_deg-pitch_pred));
 const float roll_alpha=.245f/(.245f+.010f);
 near(s.roll_deg,roll_alpha*.015f);
 t=Balance_GetTelemetry();assert(t.sample_tick==old_sample.sample_tick); /* New sample cannot alter prior control record. */
 HAL_TIM_PeriodElapsedCallback(&htim4);t=Balance_GetTelemetry();
 assert(t.sample_tick==s.sample_tick);near(t.pitch_deg,s.pitch_deg);near(t.roll_deg,s.roll_deg);near(t.gyro_dps,s.gyro_dps);near(t.pwm_cmd,(float)pwm[0]);
 tick=s.sample_tick+MPU6050_CONTROL_TIMEOUT_MS;HAL_TIM_PeriodElapsedCallback(&htim4);assert(g_bal.upright.flag);
 tick++;HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag&&!pwm[0]&&!pwm[1]);
 t=Balance_GetTelemetry();assert(!t.run&&t.pwm_cmd==0&&t.p_term==0&&t.d_term==0);
 assert(t.stop_reason==BALANCE_STOP_IMU_TIMEOUT && t.stop_sample_age_ms==51);
 float first_stop_pitch=t.stop_pitch_deg;
 tick+=10;assert(MPU6050_ReadData()==HAL_OK);
 unsigned before=speed_calls;HAL_TIM_PeriodElapsedCallback(&htim4);assert(speed_calls==before);
 t=Balance_GetTelemetry();assert(t.stop_reason==BALANCE_STOP_IMU_TIMEOUT);near(t.stop_pitch_deg,first_stop_pitch);
 read_fail=1;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
 assert(MPU6050_GetControlSample().fault==MPU6050_SAMPLE_I2C && !MPU6050_GetControlSample().raw6.present);
 accel_x=accel_y=0;accel_z=-16384;tick+=10;
 assert(MPU6050_ReadData()==HAL_ERROR);assert(!MPU6050_GetControlSample().valid);
 g_bal.stop_reason=BALANCE_STOP_NONE;g_bal.upright.flag=1;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag);
 assert(Balance_GetTelemetry().stop_reason==BALANCE_STOP_IMU_INVALID);
 assert(Balance_GetTelemetry().stop_imu_fault==MPU6050_SAMPLE_ACCEL_Z);
 near(Balance_GetTelemetry().stop_accel_norm_g,1.0f);
 accel_z=0;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);
 assert(MPU6050_GetControlSample().fault==MPU6050_SAMPLE_ACCEL_NORM);
 accel_z=32767;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);
 accel_y=0;accel_z=16384;quiet_reseed();
 read_fail=1;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
 g_bal.upright.flag=1;HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag);
 assert(Balance_GetTelemetry().stop_imu_fault==MPU6050_SAMPLE_ACCEL_Z);
 near(Balance_GetTelemetry().stop_accel_norm_g,1.0f); /* Later faults must not replace it. */
 /* A high-g frame brakes after one driven interval. Log that interval, not later coast. */
 accel_x=-1100;tick+=10;assert(MPU6050_ReadData()==HAL_OK);
 g_bal.stop_reason=BALANCE_STOP_NONE;g_bal.upright.flag=1;
 htim2.counter=65500U;htim3.counter=20U;
 HAL_TIM_PeriodElapsedCallback(&htim4);
 near(MPU6050_GetControlSample().accel_norm_g,sqrtf(1100.0f*1100.0f+16384.0f*16384.0f)/16384.0f);
 int32_t prev_cmd=pwm[0];assert(prev_cmd>0 && pwm[1]==prev_cmd);
 htim2.counter=64U;htim3.counter=65476U; /* +100 / -80 across opposite wraps. */
  gyro_x=-1234;gyro_y=2345;gyro_z=-32768;accel_y=-500;
 accel_z=32767;
 /* Short high-g vibration skips accel fusion and keeps gyro prediction; sustained high-g faults. */
 for(unsigned hi=0;hi<9U;hi++){
  tick+=10;assert(MPU6050_ReadData()==HAL_OK);
  assert(MPU6050_GetControlSample().valid);
 }
 tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);
 s=MPU6050_GetControlSample();
 assert(s.raw6.present && s.raw6.tick_ms==tick && s.sample_tick!=tick && s.raw6.ax==-1100 && s.raw6.ay==-500 && s.raw6.az==32767);
 assert(s.raw6.gx==-1234 && s.raw6.gy==2345 && s.raw6.gz==-32768);
 accel_y=0;gyro_x=gyro_z=0;assert(!s.valid && s.fault==MPU6050_SAMPLE_ACCEL_NORM);
 before=speed_calls;
 HAL_TIM_PeriodElapsedCallback(&htim4);t=Balance_GetTelemetry();
 assert(speed_calls==before && !t.run && !pwm[0] && !pwm[1]);
 assert(t.stop_reason==BALANCE_STOP_IMU_INVALID && t.stop_imu_fault==MPU6050_SAMPLE_ACCEL_NORM);
 near(t.stop_accel_norm_g,sqrtf(1100.0f*1100.0f+500.0f*500.0f+32767.0f*32767.0f)/16384.0f);
 near(s.accel_norm_g,t.stop_accel_norm_g);
 uint32_t trip_tick=tick;
 assert(t.trip_drive.tick_ms==trip_tick && t.trip_drive.window_ms==10U);
 assert(t.trip_drive.prev_pwm_cmd==prev_cmd && t.trip_drive.left_delta==100 && t.trip_drive.right_delta==-80);
 near(s.az_g,32767.0f/16384.0f);near(s.ax_g,-1100.0f/16384.0f);
 /* One near-1g frame whose direction implies -52 degrees must not re-seed. */
 accel_x=12912;accel_z=10087;tick+=10;assert(MPU6050_ReadData()==HAL_BUSY);
 assert(!MPU6050_GetControlSample().valid);
 for(unsigned i=0;i<25;i++){
   gyro_y=13100;tick+=10;assert(MPU6050_ReadData()==HAL_BUSY);
 }
 gyro_y=0;accel_x=-1100;accel_z=16384;quiet_reseed();
 near(MPU6050_GetControlSample().pitch_deg,atan2f(1100.0f,16384.0f)*57.29577951308232f);
 htim2.counter=80U;htim3.counter=65475U;
 HAL_TIM_PeriodElapsedCallback(&htim4);t=Balance_GetTelemetry();
 assert(t.valid && !t.run);
 near(t.stop_accel_norm_g,sqrtf(1100.0f*1100.0f+500.0f*500.0f+32767.0f*32767.0f)/16384.0f);
 assert(t.trip_drive.tick_ms==trip_tick && t.trip_drive.window_ms==10U);
 assert(t.trip_drive.prev_pwm_cmd==prev_cmd && t.trip_drive.left_delta==100 && t.trip_drive.right_delta==-80);
 /* Reinitialize the estimator before jumping the simulated clock. */
 read_fail=1;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
 tick=UINT32_MAX-5U;assert(MPU6050_ReadData()==HAL_OK);g_bal.upright.flag=1;tick=4;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(g_bal.upright.flag);
 assert(MPU6050_ReadData()==HAL_OK); /* 10 ms across wrap. */
 assert(MPU6050_ReadData()==HAL_ERROR); /* Zero dt. */
 assert(MPU6050_GetControlSample().fault==MPU6050_SAMPLE_DT);
 const float test_pitch_rad=(BALANCE_TILT_LIMIT_DEG+2.0f)/57.29577951308232f;
 accel_x=(int16_t)(16384.0f*sinf(test_pitch_rad));
 accel_z=(int16_t)(16384.0f*cosf(test_pitch_rad));
 tick+=10;assert(MPU6050_ReadData()==HAL_OK);g_bal.upright.flag=1;
 assert(MPU6050_GetControlSample().pitch_deg < -BALANCE_TILT_LIMIT_DEG);
 g_bal.stop_reason=BALANCE_STOP_NONE;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag&&!pwm[0]);
 t=Balance_GetTelemetry();assert(!t.run&&t.pwm_cmd==0);near(t.pitch_deg,MPU6050_GetControlSample().pitch_deg);
 assert(t.stop_reason==BALANCE_STOP_ANGLE);near(t.stop_pitch_deg,t.pitch_deg);assert(t.stop_sample_age_ms==0);
 /* Nearly 90 degrees sideways: little pitch, but never permit drive. */
 for(int sign=-1;sign<=1;sign+=2){
  read_fail=1;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
  accel_x=0;accel_y=sign*16383;accel_z=64;gyro_y=0;
  tick+=10;assert(MPU6050_ReadData()==HAL_OK);
  s=MPU6050_GetControlSample();near(s.pitch_deg,0.0f);assert(sign*s.roll_deg>89.0f);
  g_bal.stop_reason=BALANCE_STOP_NONE;g_bal.upright.flag=1;before=speed_calls;
  HAL_TIM_PeriodElapsedCallback(&htim4);t=Balance_GetTelemetry();
  assert(speed_calls==before&&!t.run&&!pwm[0]&&!pwm[1]);
  assert(t.stop_reason==BALANCE_STOP_SIDE_TILT);near(t.stop_roll_deg,s.roll_deg);
  near(t.roll_deg,s.roll_deg);near(t.stop_pitch_deg,0.0f);
 }
 uint32_t callbacks_before=tim4_callback_count;
 TIM_HandleTypeDef unrelated={.Instance=(void*)1};before=speed_calls;
 HAL_TIM_PeriodElapsedCallback(&unrelated);assert(speed_calls==before);
 assert(tim4_callback_count==callbacks_before);
 /* TIM2 is left and TIM3 right, including 16-bit reverse wrap. */
 Encoder_Speed_Init();htim2.counter=UINT16_MAX-2U;htim3.counter=6;
 HAL_TIM_PeriodElapsedCallback(&htim4);
 assert(encoder_left_delta==-3 && encoder_right_delta==6);
 assert(encoder_left_total_count==UINT32_MAX-2U && encoder_right_total_count==6U);
 htim2.counter=2;htim3.counter=4;HAL_TIM_PeriodElapsedCallback(&htim4);
 assert(encoder_left_delta==5 && encoder_right_delta==-2);
 assert(encoder_left_total_count==2U && encoder_right_total_count==4U);
 /* Fix the gains for exact PD math tests, independent of field tuning. */
 g_bal.upright.kp=25.0f;g_bal.upright.kd=0.5f;
 assert(Balance_Upright_Update(2.0f,0.0f,0.0f)==550);
 assert(Balance_Upright_Update(-2.0f,0.0f,0.0f)==-550);
 assert(Balance_Upright_Update(4.0f,0.0f,0.0f)==1100);
 assert(Balance_Upright_Update(-4.0f,0.0f,0.0f)==-1100);
 assert(Balance_Upright_Update(0.0f,10.0f,0.0f)==55);
 assert(Balance_Upright_Update(0.0f,-10.0f,0.0f)==-55);
 assert(Balance_Upright_Update(0.0f,0.0f,0.0f)==0);
 assert(Balance_Upright_Update(0.0f,2000.0f,0.0f)==6840);
 assert(Balance_Upright_Update(0.0f,-2000.0f,0.0f)==-6840);
 /* A direction change in specific force can look like 24 degrees at about 1g. */
 for (int sign=-1; sign<=1; sign+=2)
 {
  read_fail=1;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
  accel_x=-sign*1997;accel_y=0;accel_z=16262;gyro_y=0;gyro_x=-66;
  tick+=10;assert(MPU6050_ReadData()==HAL_OK);
  const float initial_pitch=MPU6050_GetControlSample().pitch_deg;
  assert(fabsf(initial_pitch-sign*7.0f)<0.01f);
  g_bal.stop_reason=BALANCE_STOP_NONE;g_bal.upright.flag=1;
  HAL_TIM_PeriodElapsedCallback(&htim4);
  accel_x=-sign*6664;accel_z=14968;
  for (int i=0; i<20; i++)
  {
   tick+=10;assert(MPU6050_ReadData()==HAL_OK);
   HAL_TIM_PeriodElapsedCallback(&htim4);
  }
  t=Balance_GetTelemetry();
  assert(t.valid && t.run && t.stop_reason==BALANCE_STOP_NONE);
  assert(fabsf(t.accel_pitch_deg-sign*24.0f)<0.01f);
  near(t.pitch_deg,initial_pitch+sign*20.0f*4.0f*pitch_accel_weight);
  /* A clean gravity measurement can still correct pitch after the disturbance. */
  accel_x=-sign*1997;accel_z=16262;
  for (int i=0; i<240; i++)
  {
   tick+=10;assert(MPU6050_ReadData()==HAL_OK);
   HAL_TIM_PeriodElapsedCallback(&htim4);
  }
  t=Balance_GetTelemetry();
  assert(t.run && fabsf(t.pitch_deg-initial_pitch)<0.05f);
  /* A real gyro-measured fall must still trip even if accel pitch stays at 7 deg. */
  gyro_y=sign*13100;
  const int max_fall_steps=(int)ceilf((BALANCE_TILT_LIMIT_DEG-fabsf(t.pitch_deg)) /
                                    (1.0f-4.0f*pitch_accel_weight))+1;
  for (int i=0; i<max_fall_steps && g_bal.upright.flag; i++)
  {
   tick+=10;assert(MPU6050_ReadData()==HAL_OK);
   HAL_TIM_PeriodElapsedCallback(&htim4);
  }
  t=Balance_GetTelemetry();
  assert(t.valid && !t.run && t.stop_reason==BALANCE_STOP_ANGLE);
  assert(sign*t.stop_pitch_deg>BALANCE_TILT_LIMIT_DEG && !pwm[0] && !pwm[1]);
 }
 BalanceAssist as={0};
 for(int sg=-1;sg<=1;sg+=2){
  for(int i=1;i<=20;i++)assert(Balance_AssistStep(&as,1,410*sg,0.5f*sg,0,0,0)==sg*(i<=4?0:(i<14?(i-4)*12:120)));
  assert(!Balance_AssistStep(&as,1,-410*sg,-0.5f*sg,0,0,0) && as.ticks==1);
  assert(!Balance_AssistStep(&as,1,410*sg,0.5f*sg,0,0,-3) && !as.ticks);
  assert(!Balance_AssistStep(&as,1,410*sg,0.5f*sg,5,0,0) && !as.ticks);
  assert(!Balance_AssistStep(&as,0,410*sg,0.5f*sg,0,0,0) && !as.ticks);
  assert(!Balance_AssistStep(&as,1,0,0,0,0,0) && !as.ticks);
 }
  /* Motor-off mechanical balance is at +12.4 on the displayed pitch axis. */
 near(ANGLE_TRIM_DEG,12.4f);
 assert(Balance_Upright_Update(12.4f,0,ANGLE_TRIM_DEG)==0);
 assert(Balance_Upright_Update(11.0f,0,ANGLE_TRIM_DEG)<0);
 assert(Balance_Upright_Update(13.5f,0,ANGLE_TRIM_DEG)>0);
 /* Drive path, not just PD math: symmetric boot ramp, immediate reversal, and brake. */
 read_fail=1;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
 accel_x=accel_y=gyro_y=0;accel_z=16384;gyro_x=-66;
  Encoder_Speed_Init();g_bal.upright.flag=1;g_bal.stop_reason=BALANCE_STOP_NONE;
 /* Use a large test gain so ±15 deg saturates BALANCE_DRIVE_MAX independent of field kp tuning. */
 g_bal.upright.kp=75.0f;
 for(unsigned i=1;i<=START_RAMP_STEPS+1U;i++){
  tick+=10;assert(MPU6050_ReadData()==HAL_OK);
  g_bal.theta_ref=(i%2U)?-15.0f:15.0f;HAL_TIM_PeriodElapsedCallback(&htim4);
  int32_t limit=(int32_t)(BALANCE_DRIVE_MAX*(i<START_RAMP_STEPS?i:START_RAMP_STEPS)/START_RAMP_STEPS);
  assert(pwm[0]==((i%2U)?limit:-limit) && pwm[1]==pwm[0]);near(Balance_GetTelemetry().pwm_cmd,(float)pwm[0]);
 }
 /* Yaw sync / damping polarity and clamp checks. */
 assert(Balance_YawStep(100, -100, 0.0f) == 0); /* straight forward */
 assert(Balance_YawStep(-100, 100, 0.0f) == 0); /* straight reverse */
 assert(Balance_YawStep(0, -100, -10.0f) > 0);  /* right faster forward (turning left) -> boost left */
 assert(Balance_YawStep(0, 100, 10.0f) < 0);    /* right faster reverse (turning right) -> boost left reverse */
 assert(Balance_YawStep(0, -5000, -200.0f) == BALANCE_YAW_MAX_PWM);
 assert(Balance_YawStep(0, 5000, 200.0f) == -BALANCE_YAW_MAX_PWM);
  /* Outer loop uses signed counts (never RPM). Test its pole and polarity. */
  Balance_SpeedInit();
  near(Balance_SpeedStep(100,100),0.0f); /* in-place turn */
  /* Fix P-only test gains to verify LPF pole, polarity and output clamp independently of field tuning. */
  g_bal.speed = (SpeedPI_t){.kp=0.12f, .ki=0.0f, .integral_max=0.10f, .output_max=0.60f, .flag=1};
  for(int sign=-1;sign<=1;sign+=2){
   Balance_SpeedReset();
   float first=Balance_SpeedStep(sign*100,-sign*100);
   near(first,-sign*0.12f*(1-expf(-6.283185307f*BALANCE_SPEED_FC_HZ/ENCODER_SAMPLE_HZ)));
   for(unsigned n=0;n<200;n++) Balance_SpeedStep(sign*100,-sign*100);
   near(Balance_SpeedStep(sign*100,-sign*100),-sign*0.12f);
   for(unsigned n=0;n<40;n++) Balance_SpeedStep(sign*2000,-sign*2000);
   near(Balance_SpeedStep(sign*2000,-sign*2000),-sign*0.60f);
   near(g_bal.speed.integral,0.0f);
  }
  Balance_SpeedInit();
  assert(g_bal.speed.kp > 0.0f && g_bal.speed.ki > 0.0f);
  assert(g_bal.speed.integral_max > 0.0f && g_bal.speed.output_max > g_bal.speed.integral_max);
  g_bal.speed = (SpeedPI_t){.kp=0.12f, .ki=1.0f, .integral_max=0.10f, .output_max=0.60f, .flag=1};
  for(unsigned n=0;n<400;n++) Balance_SpeedStep(100,-100);
  near(g_bal.speed.integral,-0.10f);
  g_bal.speed.integral=0; /* overspeed: reject I that would deepen saturation */
  Balance_SpeedStep(30000,-30000);near(g_bal.speed.integral,0);
  Balance_SpeedInit(); Encoder_Speed_Init();
  for(unsigned n=0;n<=START_RAMP_STEPS;n++){
   tick+=10;htim2.counter=(uint16_t)(htim2.counter+100);htim3.counter=(uint16_t)(htim3.counter-100);
   assert(MPU6050_ReadData()==HAL_OK);HAL_TIM_PeriodElapsedCallback(&htim4);
   t=Balance_GetTelemetry();assert(t.run);
   if(n<START_RAMP_STEPS){near(t.theta_ref,ANGLE_TRIM_DEG);near(t.v_filtered_cps,0);}
   else{
    const float expected_vf = 10000.0f * (1.0f - expf(-6.283185307f*BALANCE_SPEED_FC_HZ/ENCODER_SAMPLE_HZ));
    assert(fabsf(t.v_filtered_cps - expected_vf) < 20.0f);
    if(BALANCE_APPLY_SPEED_REF) assert(t.theta_ref<ANGLE_TRIM_DEG);
    else near(t.theta_ref,ANGLE_TRIM_DEG);
   }
  }
 /* Hold a low reverse command with the right wheel stopped. Verify the
    extra PWM reaches the motor only after the startup ramp and confirmation. */
 Encoder_Speed_Init();
 g_bal.upright.kp=3.0f;
 g_bal.upright.kd=0;
 for(unsigned n=0;n<START_RAMP_STEPS+41;n++){
  if(n==START_RAMP_STEPS+24) g_bal.upright.kp=4.5f;
  tick+=10;
  htim2.counter=(uint16_t)(htim2.counter-80);
  assert(MPU6050_ReadData()==HAL_OK);
  HAL_TIM_PeriodElapsedCallback(&htim4);
  int base=(int)g_bal.u_theta;
  assert(base<0 && g_bal.upright.flag);
  if((n>=START_RAMP_STEPS+3 && n<START_RAMP_STEPS+11) ||
     (n>=START_RAMP_STEPS+28 && n<START_RAMP_STEPS+36)){
   assert(pwm[1]<base && pwm[0]>base);
   assert(g_bal.match_add==pwm[1]-base);
  } else {
   assert(pwm[1]==base && g_bal.match_add==0);
  }
 }
 assert(encoder_right_start.applied_ticks==16 && encoder_right_start.budget_limited_ticks==5);
 assert(encoder_right_start.reserve_held_ticks==14);
 assert(encoder_start_rest_rearms==0);
 g_bal.upright.kp=1.0f; /* Both encoder counters stay still, with a low command of the same sign. */
 for(unsigned n=0;n<36;n++){
  tick+=10;
  assert(MPU6050_ReadData()==HAL_OK);
  HAL_TIM_PeriodElapsedCallback(&htim4);
  assert(g_bal.u_theta<0 && g_bal.u_theta>-300 && g_bal.match_add==0);
  assert(encoder_start_rest_rearms==(n>=30 ? 1U : 0U));
 }
 assert(!encoder_left_start.applied_ticks && !encoder_left_start.budget_limited_ticks && !encoder_left_start.reserve_held_ticks);
 accel_z=32767;
 for(unsigned hi=0;hi<9U;hi++){tick+=10;assert(MPU6050_ReadData()==HAL_OK);}
 tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);HAL_TIM_PeriodElapsedCallback(&htim4);
 assert(!g_bal.upright.flag && !pwm[0] && !pwm[1] && g_bal.stop_reason==BALANCE_STOP_IMU_INVALID);
 near(g_bal.theta_ref,ANGLE_TRIM_DEG);near(g_bal.v_filtered_cps,0);near(g_bal.speed.integral,0);
 assert(encoder_right_start.applied_ticks==16 && encoder_right_start.budget_limited_ticks==5);
 Encoder_Speed_Init();
 assert(!encoder_right_start.applied_ticks && !encoder_right_start.budget_limited_ticks && !encoder_right_start.reserve_held_ticks);
 assert(encoder_start_rest_rearms==0);
 puts("PASS: signed speed LPF, PI bounds, startup bypass, ISR reference and fault reset");
 printf("PASS: %s startup, calibration and sample decoding\n", MPU6050_ModelName());
 puts("PASS: startup drive envelope and immediate protection");
 puts("PASS: pitch resists near-1g acceleration, corrects at rest and still trips on gyro-measured falls; verified IMU filter setup and latched fault magnitude; shared drive polarity and limits; sample coherence; matching control telemetry; calibration count, bias, gyro/accel variance; inverted/zero/abnormal frames; fault latch; pitch/roll axis and side-tilt interlock; timeouts; tick wrap");
}
