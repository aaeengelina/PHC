# PHC工程生成：详细AI提示词

整理日期：2026-11-15（北京时间）。

## 用途与使用方法

这是根据当前源码整理的“重建当前工程”的提示词，不是历史对话提示词的逐字记录。

将下方“完整主提示词”提供给能够读取、修改和编译工程的AI编程助手。在现有工程上操作时，先让AI读取文件；从零建立时，需要合法的STM32Cube HAL/CMSIS支持包、启动文件和链接配置。提供现有PHC.ioc、字体与业务源码，可以提高重建的一致性。

文字提示词不能保证字体字节、CubeMX排版、HAL版本、链接布局和固件二进制逐字节一致。以下参数以生成本文时的业务源码为准，不能假定重新生成CubeMX代码会恢复所有手写逻辑。

## 完整主提示词

<!-- PROMPT_BEGIN -->

你是一名熟悉STM32F1、STM32Cube HAL、C99、PlatformIO、实时控制和主机回归测试的嵌入式工程师。请依据以下完整约束，建立或完善名为PHC的两轮平衡车工程，交付可编译文件、逐文件修改说明和验证结果。

### 1. 目标和实现边界

1. MCU为STM32F103C8T6、Cortex-M3，按64KB Flash、20KB RAM配置。
2. 当前目标是简单直立PD环，保留编码器计数和测速，为以后扩展预留类型；暂不实现速度环、转向环和位置环。
3. 速度环目标倾角修正Δθspeed固定为0，目标角度为 `g_bal.theta_ref = ANGLE_TRIM_DEG`。
4. ANGLE_TRIM_DEG初值为0.0f，这是机械中值的待标定初值，不能声称实物平衡点一定为0°。
5. 使用STM32Cube HAL，不引入Arduino、RTOS或第二套外设库。
6. 自定义代码兼容C99，允许指定成员初始化和复合字面量；禁止在C结构体成员声明中写 `float theta_ref = 0.0f`。
7. 先读取现有工程及适用的AGENTS.md，保留用户修改，不改动无关下载目录。
8. 交付完整实现，不用省略号、TODO、空函数冒充完成。HAL、CMSIS、启动文件和链接配置来自对应芯片支持包，不自造寄存器地址。
9. 未实测时不得声称已经调平、确认反馈方向或验证实机稳定性。

### 2. 工程结构及模块职责

```text
PHC/
  platformio.ini
  extra_script.py
  PHC.ioc
  Core/Inc/
    main.h
    balance.h
    mpu6050.h
    encoder.h
    tb6612.h
    oled.h
    stm32f1xx_it.h
    stm32f1xx_hal_conf.h
  Core/Src/
    main.c
    balance.c
    mpu6050.c
    encoder.c
    tb6612.c
    oled.c
    oledfont.c
    stm32f1xx_it.c
    stm32f1xx_hal_msp.c
    system_stm32f1xx.c
  tests/host/
    run_tests.py
    README.md
    include/main.h
    include/stm32f1xx_hal.h
    control_test.c
    oled_test.c
    motor_test.c
    uart_preamble.c
    uart_tests.c
  docs/
```

- main.c：时钟/外设初始化、启动校准、主循环调度、串口格式化。
- mpu6050.c：传感器读取、解码、静止校准、互补滤波和控制输入快照。
- encoder.c：硬件编码器测速、TIM4的100Hz控制回调。
- balance.c：直立PD与同一轮控制记录。
- tb6612.c：双电机PWM、方向、待机、刹车、滑行。
- oled.c：SSD1306基础显示和运行期间的排队分步显示。
- MSP、IT文件：GPIO、外设时钟、NVIC和真实中断入口。

PID_t定义在balance.h，当前不需要另建pid.c/pid.h。已有相关文件时先检查依赖，避免残留include和重复类型。

### 3. 时钟与硬件引脚

HSE=8MHz，PLL×9，SYSCLK/HCLK=72MHz，APB1=36MHz，APB2=72MHz。由于APB1预分频为2，TIM2/3/4的计数时钟为72MHz。SysTick提供1ms时间基准。

| 功能 | 外设及引脚 | 配置 |
|---|---|---|
| MPU6050和OLED总线 | I2C1 | 400kHz、7位寻址 |
| SCL / SDA | PB6 / PB7 | AF开漏 |
| 电机A PWM | TIM1_CH1 / PA8 | PWM1、高有效 |
| 电机B PWM | TIM1_CH2 / PA9 | PWM1、高有效 |
| TB6612 STBY | PA10 | 推挽输出、初始低 |
| 电机A IN1 / IN2 | PB12 / PB13 | 推挽输出、初始低 |
| 电机B IN1 / IN2 | PB14 / PB15 | 推挽输出、初始低 |
| 左编码器A / B | TIM2_CH1/CH2、PA0/PA1 | 硬件TI12编码器 |
| 右编码器A / B | TIM3_CH1/CH2、PA6/PA7 | 硬件TI12编码器 |
| 串口TX / RX | USART3、PB10/PB11 | TX为AF推挽，RX为输入 |
| SWD | PA13 / PA14 | 保留调试接口 |

不要把电机B方向写成PB0/PB1，不要把STBY写到已用于PWM的PA9。编码器是否需要外部上拉以及输入滤波参数，应按实物输出形式确认。

定时器参数：

- TIM1：PSC=0，ARR=7199，向上计数，PWM约10kHz，两路初始CCR=0。
- TIM2/3：PSC=0，ARR=65535，TI12，两个输入直接映射、上升沿、分频1、滤波初值0。
- TIM4：PSC=7199，ARR=99，每10ms更新中断，即100Hz。
- TIM4 NVIC优先级0，USART3优先级2，SysTick优先级15。
- 不在TIM4中运行I2C阻塞读取、HAL_Delay、校准、OLED刷新或阻塞串口。

### 4. PlatformIO与IntelliSense

使用以下等价配置：

```ini
[env:genericSTM32F103C8]
platform = ststm32
board = genericSTM32F103C8
framework = stm32cube
monitor_speed = 115200
extra_scripts = pre:extra_script.py
build_flags =
    -I Core/Inc
    -Wl,-u,_printf_float
build_src_filter =
    +<*>
    +<../Core/Src/>
```

extra_script.py：

```python
Import("env")
env.Replace(COMPILATIONDB_INCLUDE_TOOLCHAIN=True)
```

不能重复编译两套main、HAL或共享全局定义。使用实际安装的ARM交叉编译器，不让IntelliSense误用桌面MSVC。

生成编译数据库：

```powershell
platformio run -e genericSTM32F103C8 -t compiledb
```

VSCode的compileCommands指向实际工程的compile_commands.json，compilerPath指向本机arm-none-eabi-gcc，compilerArgs包括 `-mthumb -mcpu=cortex-m3`，IntelliSense使用ARM GCC模式。若用户打开父目录Projects，路径要相应调整，不能假设workspaceFolder就是PHC。

不要通过关闭错误波浪线代替修复包含路径或真实编译错误。现有工程的编辑器偏好先说明，再按用户要求调整。

### 5. 类型、共享变量和接口

hi2c1、htim1/2/3/4、huart3在main.c各定义一次，在main.h extern声明。g_bal在balance.c定义一次，g_tb6612的硬件配置实体在tb6612.c定义一次，相应头文件仅extern声明。头文件防重包含不能解决跨.c的重复定义。

PID_t保留：

```c
float kp, ki, kd;
float integral, prev_error, prev_measure;
float integral_max, output_max;
uint8_t use_measure_deriv;
uint8_t flag;
```

Balance_t保留：

```c
PID_t upright, speed, turn;
float theta_ref;
float u_theta;
float v_filtered;
uint32_t last_update_time;
```

upright初值：kp=20.0f，ki=0.0f，kd=0.5f，integral_max=7199.0f，output_max=7200×0.95f，use_measure_deriv=1。这些是初始参数，不是已标定结果。

使用 `(PID_t){.kp=20.0f, ...}` 这种C99复合字面量给upright赋值；实际交付代码应写全初始化成员，不要误用Balance_t类型。函数声明、定义的名称、参数和返回类型必须一致。

### 6. MPU6050初始化与单位

- 7位设备地址0x68，STM32 HAL传入0xD0。
- WHO_AM_I寄存器0x75应返回0x68；通信失败或身份不符返回错误。
- PWR_MGMT_1(0x6B)=0x01，唤醒并选择时钟。
- SMPLRT_DIV(0x19)=0x07。
- ACCEL_CONFIG(0x1C)=0x00，±2g，16384 LSB/g。
- GYRO_CONFIG(0x1B)=0x00，±250°/s，131 LSB/(°/s)。
- 没有核对DLPF组合前，不把上述分频固定宣称为125Hz。
- 从0x3B一次连续读取14字节，按AX、AY、AZ、温度、GX、GY、GZ顺序，有符号16位、高字节先解码。
- 温度=raw/340+36.53℃；加速度单位g；角速度单位°/s。
- I2C超时初始100ms，读取失败立即返回，不能继续使用未填充缓冲区。
- MyData保存解码数据；pitch/roll保存角度；gyro_bias[3]保存°/s零偏。
- 已经按131换算后的Gyro_X只减零偏，不能再除以131或65.5。

接口：

```c
HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_CalibrateGyro(void);
HAL_StatusTypeDef MPU6050_ReadData(void);
```

### 7. 启动静止校准

校准只在启动时执行，电机尚未使能，TIM4尚未启动。主循环不能反复校准，中断内不能校准。

1. 先作废控制快照，复位滤波初始化标记，等待50ms让唤醒后的陀螺仪稳定。
2. 总计尝试1000次完整14字节读取，每次尝试后延时1ms；失败样本跳过，不累加错误缓冲区。
3. 每个有效样本解码三轴加速度和三轴角速度。
4. 合加速度须在0.8～1.2g，即范数平方在0.64～1.44之间，否则校准失败。
5. 用Welford算法分别统计六个轴的均值及M2，保留负数与小数精度。
6. 有效样本不少于900个，不允许1次成功就返回校准成功。
7. 方差使用M2/(n-1)，每个角速度轴标准差≤0.25°/s，每个加速度轴标准差≤0.02g。
8. 三轴平均角速度绝对值≤25°/s，作为明显异常偏置检查；不能把稳定的2°/s零偏一概拒绝。
9. 所有检查通过后才把三个均值提交到gyro_bias；失败保留原零偏。
10. 防止0样本除法、先整数除法丢小数和有符号/无符号混合除法。

上述阈值应按实测噪声调整。仅靠均值和波动不能证明不存在恒定旋转，校准期间仍须保持整车静止。

### 8. 姿态有效性和互补滤波

当前安装约定：直立时Z轴加速度为正，俯仰绕传感器X轴。实际安装必须确认，不能认为Gyro_X对所有安装方式都代表俯仰。

每次正常采样计算 `norm_sq = ax*ax + ay*ay + az*az`。若不是有限数、norm_sq<0.25、norm_sq>2.25，或az≤0，作废快照、复位滤波初始化标志并返回HAL_ERROR。运行允许0.5～1.5g，不把倒置和全零加速度当成直立0°。

加速度角：

```c
accPitch = atan2f(ay, sqrtf(ax*ax + az*az)) * RAD_TO_DEG;
accRoll  = atan2f(ax, sqrtf(ay*ay + az*az)) * RAD_TO_DEG;
```

RAD_TO_DEG=57.29577951308232f，tau=0.245f。首次有效采样直接用accPitch/accRoll初始化pitch/roll，并保存时间，不能用尚未测得的0°参与控制。

后续更新：

```c
dt = (uint32_t)(now - prev_tick) / 1000.0f;
alpha = tau / (tau + dt);
gx_dps = MyData.Gyro_X - gyro_bias[0];
gy_dps = MyData.Gyro_Y - gyro_bias[1];
pitch = alpha*(pitch + gx_dps*dt) + (1.0f-alpha)*accPitch;
roll  = alpha*(roll  + gy_dps*dt) + (1.0f-alpha)*accRoll;
```

dt≤0或dt>0.1s时作废快照并返回错误，下次有效采样重新初始化。毫秒时间差采用无符号减法，正确处理Tick回绕。这是近直立运行约束，不承诺任意翻滚姿态估计。

### 9. 主循环和中断的数据交接

定义MPU6050_ControlSample：

```c
float pitch_deg;
float gyro_dps;
uint32_t sample_tick;
uint8_t valid;
```

gyro_dps已经减零偏。mpu6050.c内部保存private的static volatile快照，提供 `MPU6050_ControlSample MPU6050_GetControlSample(void)`。

主循环先完成读取、检查、滤波，再准备局部next对象；只在复制整组数据时进入短临界区：

```c
uint32_t saved_mask = __get_PRIMASK();
__disable_irq();
control_sample = next;
__set_PRIMASK(saved_mask);
```

读取同样在短临界区内复制为局部对象，并恢复调用前的中断状态。不能无条件enable_irq，不能认为volatile让多个字段自动成为原子操作，临界区里不能读I2C、滤波、格式化或延时。

发生读取和dt错误时原子设置valid=0。TIM4每次只读取一次快照，用同一局部对象做PD与保护，不再分别读取pitch、MyData.Gyro_X和gyro_bias。

### 10. 直立PD计算

接口：

```c
int32_t Balance_Upright_Update(float theta_deg, float gyro_dps, float theta_ref);
```

当前公式：

```c
e = theta_ref - theta_deg;
p = kp * 11.0f * e;
d = -kd * 11.0f * gyro_dps;
u = p + d;
```

- DEG_TO_PWM_GAIN=11.0f是现有实现的增益缩放，不是普适物理换算常数。
- 限幅为±(7200×0.95)=±6840，保存有符号指令到g_bal.u_theta，返回int32_t。
- D使用角速度，不额外叠加角度差分D。
- ki=0，不为了使用integral字段强行增加积分。
- theta_ref保持机械中值，不每轮设为pitch，不计算Δθspeed。
- 正负反馈方向需结合实物安装和轮子转向确认。

### 11. TIM4回调、编码器与停止

全工程只定义一次HAL_TIM_PeriodElapsedCallback，先检查TIM4，其他定时器直接返回。

每10ms：

1. 读取TIM2/3的16位计数，用 `(int16_t)(current - previous)` 求增量并保存上次值，支持一次回绕；每周期计数差不能超过对应有符号范围。
2. 累加左右总计数，速度=delta×100，单位counts/s。没有轮径、减速比和编码器参数时不虚构m/s。
3. 读取一次控制快照，计算sample_age。
4. 如果flag=0、valid=0、sample_age>50ms，或pitch超出±10°：u_theta=0、flag=0，两路TB6612_BRAKE刹车。
5. 故障保持禁止输出，不每轮重置flag=1；当前恢复方式是重启并重新校准。
6. 正常时用该快照计算PD，给两路写有符号指令并使能驱动。
7. 正常输出和故障刹车后都发布本次控制记录。

现有工程保留历史EXTI软件编码器与3ms去抖函数，当前实际路径是硬件TI12。修改已有工程时不能误接历史路径造成重复计数；从零生成时可省略未启用的历史路径。

### 12. 同一轮控制遥测

定义BalanceTelemetry_t：

```c
float pitch_deg;
float gyro_dps;
float theta_ref;
float pwm_cmd;
uint32_t sample_tick;
uint8_t valid;
uint8_t run;
```

balance.c内部保存static volatile对象，提供：

```c
void Balance_PublishTelemetry(float pitch_deg, float gyro_dps,
                              uint32_t sample_tick, uint8_t valid);
BalanceTelemetry_t Balance_GetTelemetry(void);
```

TIM4在输出或刹车后，发布实际输入、对应theta_ref、u_theta、采样时间及状态。串口只读这份完整控制记录，不能把最新传感器快照与旧PWM混配。复制时保存/恢复PRIMASK。

pwm_cmd是驱动6800限幅之前的控制指令，不是转速或最终CCR。valid是采样有效状态，run是运行许可，age是数据年龄；有效数据也可能超角度或超时，因此允许valid=1、run=0。

### 13. TB6612电机驱动

定义通道枚举、停止模式枚举、TB6612_Motor_t、TB6612_Device_t。Motor包含htim、channel、max_pwm和两组方向端口/引脚；Device包含STBY和两个Motor。

采用硬件表的固定映射，两路max_pwm=6800。提供：

```c
void TB6612_Init(TB6612_Device_t *dev);
void TB6612_Enable(TB6612_Device_t *dev, uint8_t enable);
void TB6612_SetSpeed(TB6612_Device_t *dev, TB6612_Channel_t ch, int32_t speed);
void TB6612_Stop(TB6612_Device_t *dev, TB6612_Channel_t ch, TB6612_StopMode_t mode);
```

- Init启动两个PWM通道，CCR初始0，再使能STBY；在校准和首次有效采样后才调用。
- SetSpeed先限幅±max_pwm，正数IN1高IN2低，负数IN1低IN2高，CCR为绝对值；0执行BRAKE。
- BRAKE：CCR=0，IN1=IN2=1。
- STOP滑行：先PWM归零，再IN1=IN2=0，最后CCR=ARR+1。当前ARR=7199，PWM1高有效，CCR=7200使PWM持续高，满足高阻停止条件。
- 不把单通道滑行实现为全局STBY低，以免同时停止另一通道。
- 检查dev空指针；不要把当前ARR+1实现不加说明地用于任意位宽和ARR边界。

### 14. SSD1306 OLED

128×64，7位地址0x3C，HAL地址0x78；命令控制字节0x00，显存数据控制字节0x40，与MPU共用I2C1。

保留OLED_Init、OLED_Clear、OLED_SetCursor、OLED_ShowChar、OLED_ShowString、OLED_ShowFloat。四行，每行16个8×16字符，使用完整95个可打印ASCII字形，不用全零字体冒充显示。保留现有字体及其许可。

当前字体用16个行位图字节描述字形，发送前转成SSD1306每页8列数据。初始化包括扫描、偏移、对比度、充电泵等配置，最后清屏；基础阻塞显示只在控制启动前使用。

运行期间增加：

```c
void OLED_QueueFloat(uint8_t line, uint8_t col, float num, uint8_t decimals);
void OLED_Process(void);
```

要求：

1. 每行队列包含text[17]、起始列、长度、字符offset、上/下半half、pending。
2. 用 `%+7.*f  ` 格式化，补空格覆盖旧值，按剩余列宽裁剪，拒绝越界行列。
3. 一行仍pending时跳过该行新值，不能中途覆盖半行。
4. 每次Process只处理半字符，最多两次I2C短写：3字节批量定位命令、8字节像素数据。
5. 每次写超时1ms；任一写失败后关闭后台刷新，重启再初始化。
6. 进入HAL写前检查HAL_I2C_GetState=READY、硬件BUSY=RESET，否则立即返回，避免HAL内部BUSY等待。
7. 轮流推进四行，写完上下半后推进字符，整行完成清除pending。
8. 只从主循环调用，不从TIM4访问I2C。
9. 它是分步短时间阻塞，不宣称严格无阻塞或硬实时。

### 15. USART3调试

115200、8数据位、1停止位、无校验、无硬件流控，TX/RX模式。PB10接USB转TTL的RX，PB11接TX，共地、3.3V逻辑电平。

- MSP初始化USART3_IRQn优先级2并使能，反初始化关闭IRQ。
- IT文件提供USART3_IRQHandler，调用HAL_UART_IRQHandler(&huart3)，头文件声明入口。
- 主循环UART_Debug_Update每100ms最多启动一行发送。
- static char tx_buffer[160]保存待发送文本，huart3.gState不是READY时跳过，发送完成前不改写。
- HAL_UART_Transmit_IT非阻塞启动发送；snprintf和调用发送都在中断开启时执行。
- snprintf返回值必须>0且小于缓冲区容量，不把截断前的返回长度直接用来发送。
- 使用Balance_GetTelemetry，不重新读最新MPU快照配旧输出。

输出示例：

```text
pitch=1.25,gyro=-0.18,ref=0.00,pwm_cmd=-274,run=1,valid=1,age_ms=5
```

每行末尾发送真实的回车换行 `\r\n`。启动、控制中断尚未启动时，可用有界阻塞发送打印“保持静止校准”提示。初始化/校准/首次采样失败时打印错误信息再进入错误处理。

不得在TIM4调用printf、snprintf、阻塞串口或等待UART结束。

### 16. 启动及主循环流程

启动顺序：

1. HAL_Init、时钟、GPIO、I2C1、TIM1/2/3/4、USART3初始化。
2. OLED初始化、标签显示、串口启动提示。
3. 编码器初始化并启动TIM2/3编码器。
4. 检查MPU初始化、静止校准，此时电机和TIM4控制尚未启动。
5. 初始化PD参数及固定目标角度。
6. 取得首次有效姿态，失败则不运行。
7. 初始化电机驱动、flag=1，最后启动TIM4中断；启动失败先关闭STBY再错误处理。
8. 保存主循环任务时间戳。

主循环：

- 优先按距最近采样启动时间≥10ms，执行一次MPU6050_ReadData。
- 调用串口调试函数，内部100ms节流、中断发送。
- 每200ms将GX、GY、GZ、Temp四个显示值入队，不连续刷完四行。
- 重新读Tick，仅本Tick尚未处理OLED且距最近采样启动时间<6ms时，处理一步OLED，为下一次采样至少预留4ms。
- 不用主循环HAL_Delay粗暴定时，不反复校准。
- 10ms是目标节拍，I2C和其他任务有抖动；必须区分目标周期和实测周期。

### 17. 测试和验收

使用tests/host/run_tests.py，以主机GCC和模拟HAL编译实际业务C源码，不访问硬件、不烧录。串口测试从main.c提取实际static函数，不测试另一份复制实现。

至少覆盖：

- 无有效数据时刹车；首次姿态来自测量；发布中途被打断时中断取得完整旧数据。
- 新采样发布、TIM4未执行时控制记录保持旧一轮；执行后输入输出一起更新。
- 保持调用前已关闭的PRIMASK状态。
- 校准0、1、899有效样本失败，900及1000满足其他条件时成功。
- 负数和小数偏置精度；稳定2°/s偏置通过；明显异常偏置失败且保留旧零偏。
- 三轴陀螺仪/加速度波动、异常合加速度导致失败。
- 倒置、全零、异常范数不能发布有效姿态。
- 超时、读取错误、dt=0、超角度刹车，恢复采样后不自动解除故障。
- HAL Tick回绕仍正确计算周期及数据年龄。
- OLED每步最多两次短写、BUSY跳过、pending文本不被覆盖、完成停止、右边界裁剪。
- OLED命令写和像素写分别失败后停止后台刷新。
- STOP方向均低且CCR=ARR+1，BRAKE方向均高且CCR=0，正反转和限幅正常。
- 串口100ms节流、缓冲区保护、停止和无效状态显示。

执行：

```powershell
platformio run -e genericSTM32F103C8
python tests/host/run_tests.py
```

必要时生成编译数据库，并检查USART3_IRQHandler链接到真实用户函数而不是默认弱符号。不能把编译成功等同逻辑正确，也不能把主机模拟当作实机反馈方向、机械中值、总线电气条件或最坏执行时间的验证。

### 18. 交付与学习说明

1. 明确完成内容和实际验证结果，不虚构运行过的检查。
2. 按文件列出新增、删除和替换的代码及原因。
3. 解释硬件映射、数据流、启动顺序、运行许可和停止条件。
4. 解释角度与角速度、机械中值与速度修正、pwm_cmd与最终CCR的区别。
5. 列出需实物确认的安装方向、电机方向、机械中值、Kp/Kd、噪声阈值和实际周期。
6. 不主动扩展速度环、转向环、无线调参或更换串口协议字段。
7. 必要中文注释解释临界区、方差、分步显示、故障保持，避免每行无意义重复。

现在请先检查现有工程和上述要求的差异，再完成代码，执行构建和主机回归，给出逐文件说明。

<!-- PROMPT_END -->

## 分阶段补充提示词

如果一次执行主提示词不便审查，可依次发送以下指令。每阶段继承上方所有参数及接口，不重新发明硬件映射。

### 阶段一：基础工程

“只建立或核对STM32F103C8T6的PlatformIO/Cube HAL工程、时钟、GPIO、I2C1、TIM1 PWM、TIM2/3编码器、TIM4和USART3。暂不使能电机。给出引脚与句柄定义位置，实际编译后交付。”

### 阶段二：姿态采样

“完成MPU6050读取、单位换算、静止校准、有效性检查和互补滤波。加入完整控制快照和短临界区，测试倒置、零数据、样本不足、波动和负零偏，不启动电机。”

### 阶段三：直立控制

“接入直立PD、TB6612和TIM4 100Hz控制。速度修正固定0。实现数据年龄、超角度刹车和故障保持；先校准、首次采样，再允许控制。验证PWM符号、限幅和滑行，不擅自烧录。”

### 阶段四：显示与串口

“记录TIM4同一次控制的输入输出。USART3每100ms用静态缓冲区中断发送，保护发送生命周期。OLED用四行队列和半字符分步传输，采样优先，BUSY跳过、错误停止刷新，补充主机测试。”

### 阶段五：验收

“实际执行PlatformIO编译与主机回归，生成完整代码增删说明。说明待实机验证的参数，不通过关闭报错或注释控制路径冒充修复。”

## 关键参数速查

| 参数 | 当前值 | 说明 |
|---|---|---|
| 系统频率 | 72MHz | HSE 8MHz、PLL×9 |
| TIM1 PSC / ARR | 0 / 7199 | PWM 10kHz |
| 驱动限幅 / PD限幅 | ±6800 / ±6840 | 驱动与算法分别限幅 |
| TIM4周期 / 采样目标 | 10ms / 10ms | 主循环实际抖动待测 |
| 过期条件 | 数据年龄>50ms | 刹车并保持停止 |
| 角度保护 | 超出±10° | 当前针对传感器角度 |
| 目标角度 | 初值0° | 机械中值需标定 |
| Kp / Ki / Kd | 20 / 0 / 0.5 | 初始参数 |
| 附加控制增益 | 11 | 当前实现缩放 |
| 互补滤波tau | 0.245s | alpha按实测dt计算 |
| 加速度量程 | ±2g | 16384 LSB/g |
| 陀螺仪量程 | ±250°/s | 131 LSB/(°/s) |
| 运行合加速度 | 0.5～1.5g | 同时要求Z>0 |
| 校准合加速度 | 0.8～1.2g | 静止合理性检查 |
| 校准次数 / 最少有效数 | 1000 / 900 | 波动也须通过 |
| 校准角速度标准差 | ≤0.25°/s | 三轴分别检查 |
| 校准加速度标准差 | ≤0.02g | 三轴分别检查 |
| 校准平均偏置 | 绝对值≤25°/s | 三轴分别检查 |
| USART3 | 115200、8N1 | PB10发送、PB11接收 |
| 串口周期 | 100ms | 中断发送 |
| OLED值入队周期 | 200ms | 后台分步传输 |
| OLED每步 | 半字符、最多两次写 | 每次写超时1ms |

## 为重建提供的资料

建议同时提供PHC.ioc、platformio.ini、extra_script.py、Core/Inc、Core/Src与tests/host，并保留原字体和芯片支持包。它们才是源码精确恢复的依据，提示词负责描述需求、约束和验收标准。

生成后仍须核对本轮增删明细、实际构建和回归结果；初始参数不等于实机标定结论。
