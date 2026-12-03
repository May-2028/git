# RosRobotController Encoder Demo（四路 MG310 + YX-4055AM）

编码器电机 PID 调速 Demo，已由 **单路 JGB520** 改造为 **四路 MG310（霍尔编码器版）**。

## 一、硬件分配

### 电机驱动（YX-4055AM × 4，双 PWM 控制）

| 电机 | 驱动芯片 | IN1（正转 PWM） | IN2（反转 PWM） | 编码器 A / B |
|---|---|---|---|---|
| M1 | U5 | PE14 = TIM1_CH4 | PE13 = TIM1_CH3 | PA0 / PA1 = TIM5 |
| M2 | U10 | PE11 = TIM1_CH2 | PE9 = TIM1_CH1 | PA15 / PB3 = TIM2 |
| M3 | U8 | PE5 = TIM9_CH1 | PE6 = TIM9_CH2 | PB4 / PB5 = TIM3 |
| M4 | U12 | PB9 = TIM11_CH1 | PB8 = TIM10_CH1 | PB6 / PB7 = TIM4 |

- PWM 载波：168 MHz / 84 / 100 = **20 kHz**（在可听频段之上，电机无啸叫），比较值 0~99 对应 0~99 % 占空比，分辨率 1 %。
- **M4 为什么拆成两个定时器**：PB8/PB9 只有 TIM10_CH1 / TIM11_CH1，没有同一定时器的第二个通道；而 TIM4 的 CH1/CH2（PB6/PB7）要留给 M4 编码器 —— 同一定时器不能同时做编码器计数和 PWM 输出。
- 编码器全部走**硬件正交解码**（TI12，4 倍频），ARR = 0xFFFF，用 16 bit 差值处理正反转过零，**不需要溢出中断**。

### 电机参数（MG310 霍尔版）

| 项目 | 数值 |
|---|---|
| 编码器线数 | 13 PPR |
| 减速比 | 1 : 20 |
| 输出轴一圈计数 | 13 × 4 × 20 = **1040** |
| 转速上限（限幅） | 5.0 r/s |
| PID 初值 | Kp = 1.8，Ki = 0.08，Kd = 0.06 |
| PWM 满量程 | 100（20 kHz 下 ARR = 99） |
| PWM 死区 | 6（约 6 %，对应约 0.3 r/s） |

参数集中在 `motor_porting.c` 的 `motor_init()` 与 `encoder_motor.h` 的 `MOTOR_MG310_*` 宏里。

> ⚠️ PID 增益的单位是"每 1 rps 误差输出多少个 PWM 计数"，与 PWM 量程强耦合。
> 若把载波改回 200 Hz（量程 0~999），Kp/Ki/Kd 必须**放大 10 倍**（18 / 0.8 / 0.6），死区改回 60，
> 否则闭环增益差 10 倍，不是抽就是慢。

## 二、运行现象

**上电后四路电机保持静止**（`set_point = 0`，PWM 全关），等蓝牙指令。

蓝牙模块接 USART2：`PD5 = TX`、`PD6 = RX`，默认 9600-8N1（HC-06 出厂默认）。手机用任意"蓝牙串口助手"连上后发：

| 指令 | 作用 |
|---|---|
| `1` | 启动：四路同速 `BT_START_RPS`（默认 2.0 r/s） |
| `0` | 停止：四路立即停转 |
| `S0.5` | 四路统一 0.5 r/s（负数反转，如 `S-1.2`） |
| `M1 0.5` | 只改 1 号电机（M1~M4） |
| `STOP` / `X` | 停止 |
| `?` | 查询四路实测转速 |

指令不区分大小写；**APP 关掉"发送新行"也能用**（`bt_task()` 有 60 ms 静默超时兜底）。

调试串口（USART1，PA9/PA10，115200-8N1）每 200 ms 打印一行：

```
set:2.00 | M1:2.01 M2:1.98 M3:2.03 M4:1.97 r/s
```

蓝牙那边也会收到回执，如 `OK START 2.00 r/s`、`OK STOP`。

## 三、目录结构

```
Core/Src/tim.c           TIM1(CH1~4)/TIM9/TIM10/TIM11 PWM + TIM2/3/4/5 编码器
Core/Src/main.c          外设初始化 + 上电静止 + 蓝牙指令轮询
Hiwonder/encoder_motor.c 硬件无关部分：测速 + PID 控制
Hiwonder/pid.c           PID 算法
Hiwonder/motor_porting.c 硬件适配：PWM 输出表 + 编码器采样 + 10ms 中断
Hiwonder/motor_porting.h 四路电机对外接口（motor_init / motor_set_speed_all）
Hiwonder/bt_port.c       蓝牙串口（USART2 PD5/PD6）+ 指令解析
Hiwonder/bt_port.h       蓝牙指令集与启动速度 BT_START_RPS
Hiwonder/syscall.c       printf 重定向到 UART1
```

## 四、调试顺序建议

1. **先不开 PID**：临时用 `motors[i]->set_pulse(motors[i], 300);` 直接给固定 PWM，确认每个电机的转向与 `rps` 读数符号一致；
2. 若某一路转向与读数反号，把该路 `s_hw[]` 里的 `pwm_fwd` / `pwm_rev` 对调，或把编码器 A/B 对调；
3. 单路调好 Kp 再调 Ki，最后加少量 Kd；
4. 四路一起跑时注意电源电流（MG310 堵转电流较大，建议电池直供，不要走 USB）。

> `.ioc` 已同步补入 TIM2/3/4（编码器）与 TIM9/10/11（PWM），TIM1 补齐 CH1/CH2，可以直接用 CubeMX 重新生成代码。
> 重新生成时注意三点：① 编码器 IC Filter 在 .ioc 里用的是默认 0（`tim.c` 手写版是 4，抗噪稍好，可保留手写值）；
> ② `TIM6_DAC_IRQHandler` 写在 `Hiwonder/motor_porting.c`，CubeMX 不会生成，也不会有重复定义；
> ③ `main.c` 里 `motor_init()` 与打印循环都在 `USER CODE` 区内，不会被覆盖。
