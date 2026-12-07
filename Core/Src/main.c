/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "encoder.h"
#include "stm32f1xx_hal.h"
#include "mpu6050.h"
#include "balance.h"
#include "tb6612.h"
#include <stdio.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART3_UART_Init(void);
extern TB6612_Device_t g_tb6612;
extern Balance_t g_bal;
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Startup only: control interrupts and motors have not been enabled yet. */
static void UART_Startup_Print(const char *format, ...)
{
  char message[320]; /* Full CFG, including recovery and startup-ramp fields. */
  va_list args;
  va_start(args, format);
  int length = vsnprintf(message, sizeof(message), format, args);
  va_end(args);
  if (length > 0 && length < (int)sizeof(message))
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 100U);
  }
}

static void MPU6050_ReportConfig(void)
{
  /* Read after calibration, so diagnostics cannot affect its sample timing. */
  uint8_t config[5]; /* 0x19..0x1C, plus ACCEL_CONFIG2 on the MPU-6500. */
  uint16_t config_len = MPU6050_GetStartupDiagnostic().who_am_i == MPU6500_WHO_AM_I ? 5U : 4U;
  const char *model = MPU6050_ModelName();
  uint8_t power[2]; /* PWR_MGMT_1, PWR_MGMT_2 */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR,
      SMPLRT_DIV_REG, I2C_MEMADD_SIZE_8BIT, config, config_len, 100U);
  if (status != HAL_OK)
  {
    UART_Startup_Print("%s config read FAIL: reg=0x19,hal=%u,error=0x%08lX\r\n",
        model, (unsigned int)status, (unsigned long)HAL_I2C_GetError(&hi2c1));
    return;
  }
  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, power, sizeof(power), 100U);
  if (status != HAL_OK)
  {
    UART_Startup_Print("%s config read FAIL: reg=0x6B,hal=%u,error=0x%08lX\r\n",
        model, (unsigned int)status, (unsigned long)HAL_I2C_GetError(&hi2c1));
    return;
  }
  UART_Startup_Print("%s config: div=0x%02X,dlpf=0x%02X,gyro=0x%02X,accel=0x%02X,pwr1=0x%02X,pwr2=0x%02X\r\n",
      model, (unsigned int)config[0], (unsigned int)config[1], (unsigned int)config[2],
      (unsigned int)config[3], (unsigned int)power[0], (unsigned int)power[1]);
  if (config_len == 5U)
    UART_Startup_Print("  accel_config2=0x%02X\r\n", (unsigned int)config[4]);
}

static void MPU6050_ReportStartup(const char *phase, HAL_StatusTypeDef status)
{
  MPU6050_StartupDiagnostic diagnostic = MPU6050_GetStartupDiagnostic();
  UART_Startup_Print("%s %s %s: addr7=0x%02X,who=0x%02X,reason=%s\r\n",
      MPU6050_ModelName(), phase, status == HAL_OK ? "OK" : "FAIL",
      (unsigned int)(MPU6050_ADDR >> 1), (unsigned int)diagnostic.who_am_i,
      diagnostic.reason);
  if (status != HAL_OK && diagnostic.reg == WHO_AM_I_REG && diagnostic.hal_status == HAL_OK)
  {
    UART_Startup_Print("  supported_who=0x%02X,0x%02X\r\n", MPU6050_WHO_AM_I, MPU6500_WHO_AM_I);
  }
  else if (status != HAL_OK)
  {
    UART_Startup_Print("  axis=%c,value=%.4f,limit=%.4f\r\n",
        diagnostic.axis, (double)diagnostic.value, (double)diagnostic.limit);
  }
  UART_Startup_Print("  last_failed_i2c_status=%u,error=0x%08lX,reg=0x%02X\r\n",
      (unsigned int)diagnostic.hal_status, (unsigned long)diagnostic.i2c_error,
      (unsigned int)diagnostic.reg);
  if (diagnostic.attempts != 0U)
  {
    /* Print after acquisition so UART output cannot stretch calibration samples. */
    UART_Startup_Print("  attempts=%lu,valid=%lu,read_fail=%lu,elapsed_ms=%lu\r\n",
        (unsigned long)diagnostic.attempts, (unsigned long)diagnostic.sample_count,
        (unsigned long)diagnostic.read_failures, (unsigned long)diagnostic.elapsed_ms);
    UART_Startup_Print("  last_accel_g=[%.4f,%.4f,%.4f],norm_g=%.4f\r\n",
        (double)diagnostic.last_accel_g[0], (double)diagnostic.last_accel_g[1],
        (double)diagnostic.last_accel_g[2], (double)diagnostic.last_accel_norm_g);
    if (diagnostic.sample_count >= 2U)
    {
      UART_Startup_Print("  gyro_mean_dps=[%.4f,%.4f,%.4f]\r\n",
          (double)diagnostic.gyro_mean_dps[0], (double)diagnostic.gyro_mean_dps[1],
          (double)diagnostic.gyro_mean_dps[2]);
      UART_Startup_Print("  gyro_stddev_dps=[%.4f,%.4f,%.4f]\r\n",
          (double)diagnostic.gyro_stddev_dps[0], (double)diagnostic.gyro_stddev_dps[1],
          (double)diagnostic.gyro_stddev_dps[2]);
      UART_Startup_Print("  accel_stddev_g=[%.4f,%.4f,%.4f]\r\n",
          (double)diagnostic.accel_stddev_g[0], (double)diagnostic.accel_stddev_g[1],
          (double)diagnostic.accel_stddev_g[2]);
    }
  }
}

/* 仅在主循环调用；缓冲区由 USART3 中断读取，发送完成前不能改写。 */
static int32_t UART_EncoderDelta(uint32_t total, uint32_t last_total)
{
  uint32_t delta = total - last_total;
  return (delta <= INT32_MAX) ? (int32_t)delta : -1 - (int32_t)(UINT32_MAX - delta);
}

static unsigned int UART_ReadMotorInputs(const TB6612_Motor_t *motor)
{
  return (HAL_GPIO_ReadPin(motor->in1_port, motor->in1_pin) == GPIO_PIN_SET ? 10U : 0U) +
         (HAL_GPIO_ReadPin(motor->in2_port, motor->in2_pin) == GPIO_PIN_SET ? 1U : 0U);
}

/* Append outside TIM4; no extra sensor transactions. */
static int UART_AppendRaw6(char *buf, size_t cap, int used, const MPU6050_Raw6 *r)
{
  if (used < 0 || (size_t)used >= cap) return -1;
  size_t left = cap - (size_t)used;
  int n = r->present ? snprintf(buf+used, left,
      ",raw_ms=%lu,raw6=%d:%d:%d:%d:%d:%d\r\n", (unsigned long)r->tick_ms,
      (int)r->ax,(int)r->ay,(int)r->az,(int)r->gx,(int)r->gy,(int)r->gz)
      : snprintf(buf+used, left, ",raw6=NA\r\n");
  return n >= 0 && (size_t)n < left ? used+n : -1;
}

static void UART_Debug_Update(void)
{
  static char tx_buffer[704];
  static uint32_t last_send_tick, last_count, last_left_total, last_right_total;
  static uint8_t have_baseline;
  uint32_t now = HAL_GetTick();

  /* Only a frozen trace is printable. Retry the same row if TX was busy. */
  static unsigned trace_index;
  BalanceTraceRow row;
  unsigned count = Balance_TraceRead(trace_index, &row);
  if (count) {
    if (huart3.gState != HAL_UART_STATE_READY) return;
    int n = snprintf(tx_buffer, sizeof(tx_buffer),
        "TRC,i=%u,n=%u,t_ms=%lu,age_ms=%lu,valid=%u,fault=%s,pitch=%.2f,acc_pitch=%.2f,gyro=%.2f,acc_g=%.3f,pwm_cmd=%ld,stop=%s,ax_g=%.3f,ay_g=%.3f,az_g=%.3f,assist=%d,trim=%d,match_add=%d,L_dcnt=%d,R_dcnt=%d,ref=%.2f,vf_cps=%.0f",
        trace_index+1U, count, (unsigned long)row.tick_ms, (unsigned long)(row.tick_ms-row.sample_tick),
        (unsigned)row.valid, MPU6050_SampleFaultName(row.fault), (double)row.pitch_deg,
        (double)row.accel_pitch_deg, (double)row.gyro_dps, (double)row.accel_norm_g,
        (long)row.pwm_cmd, Balance_StopReasonName(row.stop), (double)row.ax_g, (double)row.ay_g, (double)row.az_g,
        (int)row.assist, (int)row.wheel_trim, (int)row.match_add, (int)row.left_delta, (int)row.right_delta, (double)row.theta_ref, (double)row.v_filtered_cps);
    n = UART_AppendRaw6(tx_buffer, sizeof(tx_buffer), n, &row.raw6);
    if (n > 0 && n < (int)sizeof(tx_buffer) &&
        HAL_UART_Transmit_IT(&huart3, (uint8_t *)tx_buffer, (uint16_t)n) == HAL_OK) ++trace_index;
    return;
  }
  if ((uint32_t)(now - last_send_tick) < 100U)
  {
    return;
  }
  last_send_tick = now;
  if (huart3.gState != HAL_UART_STATE_READY)
  {
    return; /* 上一行尚未发送完成，本次跳过。 */
  }

  /* Grab the control record, output registers and encoder totals together. */
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  BalanceTelemetry_t telemetry = Balance_GetTelemetry();
  uint32_t pwm_left = __HAL_TIM_GET_COMPARE(g_tb6612.motor_a.htim, g_tb6612.motor_a.channel);
  uint32_t pwm_right = __HAL_TIM_GET_COMPARE(g_tb6612.motor_b.htim, g_tb6612.motor_b.channel);
  unsigned int in_left = UART_ReadMotorInputs(&g_tb6612.motor_a);
  unsigned int in_right = UART_ReadMotorInputs(&g_tb6612.motor_b);
  uint32_t control_count = tim4_callback_count;
  uint32_t left_total = encoder_left_total_count;
  uint32_t right_total = encoder_right_total_count;
  EncoderStartCounts left_start = encoder_left_start;
  EncoderStartCounts right_start = encoder_right_start;
  uint32_t rest_rearms = encoder_start_rest_rearms;
  unsigned int stby = HAL_GPIO_ReadPin(g_tb6612.stby_port, g_tb6612.stby_pin) == GPIO_PIN_SET;
  now = HAL_GetTick();
  __set_PRIMASK(saved_mask);

  if (!have_baseline && control_count == 0U)
  {
    return; /* No real control frame since startup yet. */
  }
  uint32_t window_steps = control_count - last_count;
  uint32_t window_ms = 0U;
  int32_t left_cps = 0, right_cps = 0;
  if (have_baseline && window_steps > 0U && window_steps <= ENCODER_SAMPLE_HZ)
  {
    window_ms = window_steps * (1000U / ENCODER_SAMPLE_HZ);
    /* At most 100 signed 16-bit deltas: scaling by 100 fits in int32_t. */
    left_cps = UART_EncoderDelta(left_total, last_left_total) * (int32_t)ENCODER_SAMPLE_HZ /
               (int32_t)window_steps;
    right_cps = UART_EncoderDelta(right_total, last_right_total) * (int32_t)ENCODER_SAMPLE_HZ /
                (int32_t)window_steps;
  }

  int length = snprintf(tx_buffer, sizeof(tx_buffer),
      "DBG,t_ms=%lu,ctrl_age_ms=%lu,pitch=%.2f,roll=%.2f,ref=%.2f,gyro=%.2f,p=%.1f,d=%.1f,pwm_cmd=%.0f,"
      "L_pwm=%lu,L_in=%02u,L_cps=%ld,R_pwm=%lu,R_in=%02u,R_cps=%ld,enc_ms=%lu,startL=%lu:%lu,startR=%lu:%lu,startHold=%lu:%lu,startIdle=%lu,"
      "run=%u,valid=%u,age_ms=%lu,stop=%s,trip_imu=%s,trip_pitch=%.2f,trip_roll=%.2f,trip_age_ms=%lu,tim4=%lu,stby=%u,trip_accel_g=%.3f,"
      "trip_t_ms=%lu,trip_pre_ms=%u,trip_pre_cmd=%ld,trip_L_dcnt=%d,trip_R_dcnt=%d,acc_pitch=%.2f,assist=%d,vf_cps=%.0f",
      (unsigned long)now, (unsigned long)telemetry.ctrl_age_ms, (double)telemetry.pitch_deg, (double)telemetry.roll_deg,
      (double)telemetry.theta_ref,
      (double)telemetry.gyro_dps, (double)telemetry.p_term, (double)telemetry.d_term,
      (double)telemetry.pwm_cmd, (unsigned long)pwm_left, in_left, (long)left_cps,
      (unsigned long)pwm_right, in_right, (long)right_cps, (unsigned long)window_ms,
      (unsigned long)left_start.applied_ticks, (unsigned long)left_start.budget_limited_ticks,
      (unsigned long)right_start.applied_ticks, (unsigned long)right_start.budget_limited_ticks,
      (unsigned long)left_start.reserve_held_ticks, (unsigned long)right_start.reserve_held_ticks,
      (unsigned long)rest_rearms, (unsigned int)telemetry.run, (unsigned int)telemetry.valid,
      (unsigned long)(now - telemetry.sample_tick), Balance_StopReasonName(telemetry.stop_reason),
      MPU6050_SampleFaultName(telemetry.stop_imu_fault), (double)telemetry.stop_pitch_deg,
      (double)telemetry.stop_roll_deg,
      (unsigned long)telemetry.stop_sample_age_ms, (unsigned long)control_count, stby,
      (double)telemetry.stop_accel_norm_g, (unsigned long)telemetry.trip_drive.tick_ms,
      (unsigned int)telemetry.trip_drive.window_ms, (long)telemetry.trip_drive.prev_pwm_cmd,
      (int)telemetry.trip_drive.left_delta, (int)telemetry.trip_drive.right_delta,
      (double)telemetry.accel_pitch_deg, (int)telemetry.assist, (double)telemetry.v_filtered_cps);
  length = UART_AppendRaw6(tx_buffer, sizeof(tx_buffer), length, &telemetry.raw6);
  if (length > 0 && length < (int)sizeof(tx_buffer) &&
      HAL_UART_Transmit_IT(&huart3, (uint8_t *)tx_buffer, (uint16_t)length) == HAL_OK)
  {
    /* Encoder window ends on this accepted frame, not on dropped attempts. */
    last_count = control_count;
    last_left_total = left_total;
    last_right_total = right_total;
    have_baseline = 1U;
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();

  /* USER CODE BEGIN 2 */
    static const uint8_t startup_message[] = "PHC USART3 ready; format=DBG2; keep still for gyro calibration.\r\n";
    /* 此时控制中断尚未启动，可以使用有超时的阻塞发送。 */
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)startup_message,
                            sizeof(startup_message) - 1U, 20U);
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
      Error_Handler();
    }
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
      Error_Handler();
    }
    // 校准仅在启动时执行，此时尚未使能电机或启动控制中断。
    HAL_StatusTypeDef mpu_status = MPU6050_Init();
    if (mpu_status != HAL_OK)
    {
      MPU6050_ReportStartup("init", mpu_status);
      Error_Handler();
    }
    /* Defer all new UART traffic until calibration has finished. */
    mpu_status = MPU6050_CalibrateGyro();
    UART_Startup_Print("%s init OK\r\n", MPU6050_ModelName());
    MPU6050_ReportStartup("calibration", mpu_status);
    MPU6050_ReportConfig();
    if (mpu_status != HAL_OK)
    {
      Error_Handler();
    }
    /* Before the first control sample and motor enable; never run this in TIM4. */
    for (unsigned i=1; i<=8; ++i) {
      MPU6050_GZProbe probe;
      HAL_StatusTypeDef s = MPU6050_ReadGZProbe(&probe);
      if (s != HAL_OK) {
        UART_Startup_Print("GZCHK,i=%u,read_error=%u\r\n", i, (unsigned)s);
        break;
      }
      UART_Startup_Print("GZCHK,i=%u,lo_before=%02X,burst_hi=%02X,burst_lo=%02X,lo_after=%02X\r\n",
          i,(unsigned)probe.lo_before,(unsigned)probe.burst_hi,(unsigned)probe.burst_lo,(unsigned)probe.lo_after);
    }
    g_bal.upright = (UprightPD_t){
        .kp = BALANCE_UPRIGHT_KP_DEFAULT,
        .kd = BALANCE_UPRIGHT_KD_DEFAULT
    };
    Balance_SpeedInit();
#ifdef PHC_BENCH_A
    float start_target = 5.0f;
    UART_Startup_Print("CFG,mode=bench_a1,driver=A,encoder=TIM2,pwm_top=%u,steps=450:700:1000:1400,both_signs=1,on_ms=500,brake_ms=1000,settle_ms=2000\r\n", (unsigned)PWM_MAX);
    UART_Startup_Print("BENCH,lift_wheels,hold_pitch=5.0,then=13.5,one_pass\r\n");
#else
    const float start_target = g_bal.theta_ref;
    UART_Startup_Print("CFG,kp=%.2f,kd=%.2f,ref=%.2f,pwm_top=%u,ctrl_hz=%u,log_ms=100,"
        "L=A/TIM2,L_rev=%u,R=B/TIM3,R_rev=%u,pitch_map=-accX/+gyroY,drive_sign=%d,tilt_lim=%.2f,trace_cap=%u,imu_reseed=quiet200,start_ramp_ms=%u,imu_diag=raw6,gz_read=burst15,wheel_match=dz1,anorm_streak=10,speed_loop=" BALANCE_SPEED_MODE "\r\n",
        (double)g_bal.upright.kp, (double)g_bal.upright.kd, (double)g_bal.theta_ref,
        (unsigned int)PWM_MAX, (unsigned int)ENCODER_SAMPLE_HZ,
        (unsigned int)g_tb6612.motor_a.reverse_direction,
        (unsigned int)g_tb6612.motor_b.reverse_direction, BALANCE_DRIVE_SIGN,
        (double)BALANCE_TILT_LIMIT_DEG, BALANCE_TRACE_CAPACITY, START_RAMP_STEPS * 1000U / ENCODER_SAMPLE_HZ);
#endif
    /* The stand can be stationary enough for gyro calibration at a large pitch error. */
    BalanceStartHold start_hold = {0};
    uint32_t last_wait_report = HAL_GetTick() - 500U;
    for (;;)
    {
      HAL_StatusTypeDef read_status = MPU6050_ReadData();
      MPU6050_ControlSample sample = MPU6050_GetControlSample();
      uint32_t now = HAL_GetTick();
      HAL_StatusTypeDef pose = Balance_CheckStartPose(&start_hold, &sample, now, start_target);
      if (read_status != HAL_OK || pose == HAL_ERROR)
      {
        UART_Startup_Print("ARM,halt,read=%u,valid=%u,fault=%s,pitch=%.2f,roll=%.2f,age_ms=%lu\r\n",
            (unsigned)read_status, (unsigned)sample.valid, MPU6050_SampleFaultName(sample.fault),
            (double)sample.pitch_deg, (double)sample.roll_deg, (unsigned long)(now - sample.sample_tick));
        Error_Handler();
      }
#ifdef PHC_BENCH_A
      if (pose == HAL_OK && start_target != g_bal.theta_ref) {
        start_target = g_bal.theta_ref;
        start_hold = (BalanceStartHold){0};
        UART_Startup_Print("BENCH,hold_pitch=%.2f,keep_suspended\r\n", (double)start_target);
        pose = HAL_BUSY; /* Require a new continuous hold at the second position. */
      }
#endif
      if (pose == HAL_OK) break;
      if (now - last_wait_report >= 500U)
      {
        last_wait_report = now;
        UART_Startup_Print("ARM,wait,pitch=%.2f,ref=%.2f,gyro=%.2f,window_deg=%.1f,max_dps=%.1f,hold_ms=%u\r\n",
            (double)sample.pitch_deg, (double)start_target, (double)sample.gyro_dps,
            (double)BALANCE_START_PITCH_WINDOW_DEG, (double)BALANCE_START_MAX_PITCH_RATE_DPS,
            BALANCE_START_HOLD_MS);
      }
      HAL_Delay(1000U / ENCODER_SAMPLE_HZ);
    }
    Encoder_Speed_Init(); /* Exclude wheel motion while positioning the car. */
    TB6612_Init(&g_tb6612);
    UART_Startup_Print("MOTOR TIM1: CR1=0x%04lX,CCER=0x%04lX,BDTR=0x%04lX\r\n",
        (unsigned long)htim1.Instance->CR1, (unsigned long)htim1.Instance->CCER,
        (unsigned long)htim1.Instance->BDTR);
    g_bal.upright.flag = 1;
    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
    {
      TB6612_Enable(&g_tb6612, 0);
      Error_Handler();
    }
    uint32_t last_sample_period = UINT32_MAX;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (Encoder_ClaimIMUSlot(&last_sample_period))
    {
      // 失败时驱动会将控制快照标为无效，TIM4 随后执行刹车。
      MPU6050_ReadData();
    }
    UART_Debug_Update();
  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 7199;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 7199;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 99;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
