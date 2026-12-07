static void check_trace(unsigned history){
 BalanceTraceRow row;
 MPU6050_ControlSample sample={.valid=1,.accel_norm_g=1.0f};
 for(unsigned i=1;i<=history;i++){
   sample.sample_tick=i*10U-2U;g_bal.u_theta=(float)i;
   Balance_TraceRecord(&sample,i*10U,(int16_t)i,-(int16_t)i);
 }
 assert(!Balance_TraceRead(0,&row));
 unsigned trip=(history+1U)*10U;
 sample.raw6=(MPU6050_Raw6){.present=1,.tick_ms=trip-1U,.ax=-11,.ay=22,.az=33,.gx=44,.gy=-55,.gz=66};
 sample.valid=0;sample.fault=MPU6050_SAMPLE_ACCEL_NORM;sample.accel_norm_g=1.75f;
 g_bal.u_theta=0;g_bal.stop_reason=BALANCE_STOP_IMU_INVALID;Balance_TraceRecord(&sample,trip,-958,0);
 Balance_TraceRecord(&sample,trip+10U,0,37); /* cannot overwrite the first stop */
 unsigned n=history+1U<BALANCE_TRACE_CAPACITY?history+1U:BALANCE_TRACE_CAPACITY;
 for(unsigned i=0;i<n;i++){
   assert(Balance_TraceRead(i,&row)==n && row.tick_ms==trip-(n-1U-i)*10U);
   huart3.gState=HAL_UART_STATE_READY;fail_send=1;UART_Debug_Update();assert(sends==i);
   fail_send=0;UART_Debug_Update();assert(sends==i+1U);
   char prefix[80];snprintf(prefix,sizeof(prefix),"TRC,i=%u,n=%u,t_ms=%lu,",i+1U,n,(unsigned long)row.tick_ms);
   assert(strncmp(sent_text,prefix,strlen(prefix))==0);
   if(i+1U==n){assert(strstr(sent_text,"L_dcnt=-958,R_dcnt=0,"));assert(strstr(sent_text,"raw6=-11:22:33:44:-55:66\r\n"));assert(row.raw6.tick_ms==trip-1U);assert(strstr(sent_text,"valid=0,fault=accel_norm"));assert(strstr(sent_text,"acc_g=1.750,pwm_cmd=0,stop=imu_invalid"));}
   else {assert(row.valid && row.pwm_cmd==(int32_t)(row.tick_ms/10U));assert(row.left_delta==row.pwm_cmd && row.right_delta==-row.pwm_cmd);}
   UART_Debug_Update();assert(sends==i+1U && !memcmp(active_buffer,sent_text,active_length));
 }
 assert(!Balance_TraceRead(n,&row));huart3.gState=HAL_UART_STATE_READY;UART_Debug_Update();assert(sends==n);
 puts("PASS: frozen trace order, brake sample, busy UART and retry");
}
int main(int argc,char **argv){
 if(argc>1){check_trace(argv[1][0]=='s'?1U:35U);return 0;}
 tick=100;UART_Debug_Update();assert(sends==0); /* No TIM4 record yet. */
 g_bal.theta_ref=.5f;g_bal.u_theta=-123;g_bal.upright.flag=1;
 g_bal.p_term=-100;g_bal.d_term=-23;
 htim1.ccr[0]=htim1.ccr[1]=123;test_gpioa.output=GPIO_PIN_10;tim4_callback_count=9;
 test_gpiob.output=GPIO_PIN_12|GPIO_PIN_15;
 encoder_start_rest_rearms=2;
 encoder_left_start=(EncoderStartCounts){3,17,8};encoder_right_start=(EncoderStartCounts){4,19,9};
 encoder_left_total_count=UINT32_MAX-9U;encoder_right_total_count=20;
 Balance_PublishTelemetry(&(MPU6050_ControlSample){.pitch_deg=1.25f,.accel_pitch_deg=23.75f,.roll_deg=-3.0f,.gyro_dps=2.5f,.sample_tick=180,.raw6={.present=1,.tick_ms=179,.ax=1,.ay=-2,.az=3,.gx=-4,.gy=5,.gz=-6},.valid=1},183U);
 tick=199;UART_Debug_Update();assert(!sends);
 tick=200;UART_Debug_Update();assert(sends==1);
 assert(strcmp(sent_text,
   "DBG,t_ms=200,ctrl_age_ms=3,pitch=1.25,roll=-3.00,ref=0.50,gyro=2.50,p=-100.0,d=-23.0,pwm_cmd=-123,"
   "L_pwm=123,L_in=10,L_cps=0,R_pwm=123,R_in=01,R_cps=0,enc_ms=0,startL=3:17,startR=4:19,startHold=8:9,startIdle=2,"
   "run=1,valid=1,age_ms=20,stop=none,trip_imu=none,trip_pitch=0.00,trip_roll=0.00,trip_age_ms=0,tim4=9,stby=1,trip_accel_g=0.000,"
   "trip_t_ms=0,trip_pre_ms=0,trip_pre_cmd=0,trip_L_dcnt=0,trip_R_dcnt=0,acc_pitch=23.75,assist=0,vf_cps=0,raw_ms=179,raw6=1:-2:3:-4:5:-6\r\n")==0);
 /* Live controller fields must not overwrite the published control record. */
 g_bal.theta_ref=9;g_bal.u_theta=999;g_bal.p_term=999;g_bal.d_term=10;g_bal.upright.flag=0;
 tick=300;UART_Debug_Update();assert(sends==1);assert(!memcmp(active_buffer,sent_text,active_length));
 tim4_callback_count=29;encoder_left_total_count=30;encoder_right_total_count=UINT32_MAX-19U;
 huart3.gState=HAL_UART_STATE_READY;tick=400;UART_Debug_Update();assert(sends==2);
 assert(strstr(sent_text,"ref=0.50,gyro=2.50,p=-100.0,d=-23.0,pwm_cmd=-123")!=NULL);
 assert(strstr(sent_text,"L_in=10,L_cps=200,R_pwm=123,R_in=01,R_cps=-200,enc_ms=200")!=NULL);
 tim4_callback_count=39;encoder_left_total_count=40;encoder_right_total_count=UINT32_MAX-29U;
 encoder_left_start.applied_ticks=12;encoder_right_start.budget_limited_ticks=32;
 huart3.gState=HAL_UART_STATE_READY;fail_send=1;tick=500;UART_Debug_Update();assert(sends==2);fail_send=0;
 g_bal.u_theta=0;g_bal.p_term=g_bal.d_term=0;g_bal.stop_reason=BALANCE_STOP_IMU_INVALID;
 g_bal.stop_imu_fault=MPU6050_SAMPLE_ACCEL_NORM;g_bal.stop_pitch_deg=2.15f;g_bal.stop_roll_deg=8.0f;
 g_bal.stop_accel_norm_g=1.625f;
 g_bal.trip_drive=(BalanceTripDrive_t){.tick_ms=580,.prev_pwm_cmd=-1432,.left_delta=-342,.right_delta=274,.window_ms=10};
 g_bal.stop_sample_age_ms=10;htim1.ccr[0]=htim1.ccr[1]=0;
 test_gpiob.output=GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
 Balance_PublishTelemetry(&(MPU6050_ControlSample){.pitch_deg=1.0f,.gyro_dps=1.0f,.sample_tick=590,.valid=1},593U); /* IMU already recovered; first failure remains. */
 tim4_callback_count=49;encoder_left_total_count=50;encoder_right_total_count=UINT32_MAX-39U;
 tick=600;UART_Debug_Update();assert(sends==3);
 assert(strstr(sent_text,"startL=12:17,startR=4:32,startHold=8:9,startIdle=2,"));
 assert(strstr(sent_text,"L_pwm=0,L_in=11,L_cps=100,R_pwm=0,R_in=11,R_cps=-100,enc_ms=200")!=NULL);
 assert(strstr(sent_text,"run=0,valid=1,age_ms=10,stop=imu_invalid,trip_imu=accel_norm,trip_pitch=2.15,trip_roll=8.00,trip_age_ms=10,tim4=49,stby=1,trip_accel_g=1.625")!=NULL);
 g_bal.stop_imu_fault=MPU6050_SAMPLE_OK;g_bal.stop_accel_norm_g=0.0f;
 g_bal.trip_drive=(BalanceTripDrive_t){0};
 huart3.gState=HAL_UART_STATE_READY;tick=UINT32_MAX-10U;tim4_callback_count=UINT32_MAX-4U;
 UART_Debug_Update();assert(sends==4);
 assert(strstr(sent_text,"enc_ms=0")!=NULL); /* Ignore overly long encoder windows. */
 assert(strstr(sent_text,"stop=imu_invalid,trip_imu=accel_norm")!=NULL);
 assert(strstr(sent_text,"trip_accel_g=1.625,trip_t_ms=580,trip_pre_ms=10,trip_pre_cmd=-1432,trip_L_dcnt=-342,trip_R_dcnt=274,acc_pitch=0.00,assist=0,vf_cps=0,raw6=NA\r\n")!=NULL);
 huart3.gState=HAL_UART_STATE_READY;tick=88;UART_Debug_Update();assert(sends==4);
 tick=89;tim4_callback_count=5;encoder_left_total_count=70;encoder_right_total_count=UINT32_MAX-59U;
 UART_Debug_Update();assert(sends==5);
 assert(strstr(sent_text,"L_in=11,L_cps=200,R_pwm=0,R_in=11,R_cps=-200,enc_ms=100")!=NULL);
 puts("PASS: UART snapshots, P/D, motor pins, encoder windows and wrap, fault latch, nonblocking buffer");
}
