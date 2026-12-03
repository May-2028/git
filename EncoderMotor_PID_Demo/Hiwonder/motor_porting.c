/**
 * @file motor_porting.c
 * @author Lu Yongping (Lucas@hiwonder.com)  四路改造：MG310 + YX-4055AM
 * @brief 编码器电机测速示例，马达硬件接口适配（四路）
 * @version 0.2
 * @date 2023-07-12
 *
 * @copyright Copyright (c) 2023
 */

#include "tim.h"
#include "encoder_motor.h"
#include "motor_porting.h"

/*
 * ============================ 硬件分配表 ============================
 *
 *  电机  驱动芯片   IN1(正转PWM)        IN2(反转PWM)       编码器 A/B
 *  M1    U5         PE14 TIM1_CH4       PE13 TIM1_CH3      PA0  / PA1   TIM5
 *  M2    U10        PE11 TIM1_CH2       PE9  TIM1_CH1      PA15 / PB3   TIM2
 *  M3    U8         PE5  TIM9_CH1       PE6  TIM9_CH2      PB4  / PB5   TIM3
 *  M4    U12        PB9  TIM11_CH1      PB8  TIM10_CH1     PB6  / PB7   TIM4
 *
 * YX-4055AM 双 PWM 真值表（sign-magnitude 驱动）：
 *   IN1 = PWM, IN2 = 0   -> 正转，占空比调速
 *   IN1 = 0,   IN2 = PWM -> 反转，占空比调速
 *   IN1 = 0,   IN2 = 0   -> 停转（自由滑行）
 *   IN1 = 1,   IN2 = 1   -> 刹车（本工程不用）
 *
 * 注意：M4 的 PB8/PB9 只能落在 TIM10_CH1 / TIM11_CH1 上（PB8/PB9 没有同一
 *       定时器的第二个通道），所以 M4 的正反转 PWM 由两个定时器分别输出。
 *       由于同一时刻只有一路在输出 PWM、另一路恒为 0，相位不一致没有影响。
 * ====================================================================
 */

/* 每路电机的硬件资源 */
typedef struct {
    TIM_HandleTypeDef *pwm_fwd_tim; /* 正转 PWM 定时器 */
    uint32_t           pwm_fwd_ch;  /* 正转 PWM 通道 */
    TIM_HandleTypeDef *pwm_rev_tim; /* 反转 PWM 定时器 */
    uint32_t           pwm_rev_ch;  /* 反转 PWM 通道 */
    TIM_HandleTypeDef *enc_tim;     /* 编码器定时器 */
} MotorHw_t;

static const MotorHw_t s_hw[MOTOR_COUNT] = {
    /* M1 */ { &htim1, TIM_CHANNEL_4, &htim1, TIM_CHANNEL_3, &htim5 },
    /* M2 */ { &htim1, TIM_CHANNEL_2, &htim1, TIM_CHANNEL_1, &htim2 },
    /* M3 */ { &htim9, TIM_CHANNEL_1, &htim9, TIM_CHANNEL_2, &htim3 },
    /* M4 */ { &htim11, TIM_CHANNEL_1, &htim10, TIM_CHANNEL_1, &htim4 },
};

/* 全局变量 */
EncoderMotorObjectTypeDef motor1; /* 电机对象实例 */
EncoderMotorObjectTypeDef motor2;
EncoderMotorObjectTypeDef motor3;
EncoderMotorObjectTypeDef motor4;

EncoderMotorObjectTypeDef *const motors[MOTOR_COUNT] = {
    &motor1, &motor2, &motor3, &motor4
};

/* 编码器软件累计（定时器 ARR = 0xFFFF，用 16bit 差值天然处理正反转过零） */
static int16_t s_enc_last[MOTOR_COUNT]  = { 0 };
static int64_t s_enc_total[MOTOR_COUNT] = { 0 };

/* ===== 编码器方向修正 =====
 * 1 = 把计数取反，0 = 保持原样，按通道（M1~M4）单独设置。
 *
 * 判断依据：断电后用手把轮子往"小车前进方向"拨，然后看调试口的 rps：
 *   读到正数 -> 方向正确，填 0
 *   读到负数 -> 方向反了，填 1
 *
 * 方向反了会发生什么：PID 的误差 = 设定值 - 实际值，读数一直变负，
 * 误差越算越大，PWM 冲到满量程，闭环变成正反馈，直接飞车。
 *
 * 实测结论（12-01，12.4V 供电，目标 0.15 r/s）：
 *   全设 1：M1/M2 收敛到 0.10~0.19；M3/M4 在 +14 / -14 之间来回跳
 * 关键判据——M3/M4 的符号在两次采样间互换（+14 → -14），说明它们在
 * "正转-反转"之间来回振荡，而不是稳定朝一个方向飞车。
 * 稳定单符号 = 方向接反；符号来回换 = 方向正确但增益过大。
 * 所以四路统一取反（方向都是反的），问题在 PID 增益，见 KP 调整。
 */
static const int8_t s_enc_invert[MOTOR_COUNT] = { 1, 1, 1, 1 };

/* ===== 逐路 PID 比例增益 =====
 * 【量纲说明——这是最容易调错的地方】
 * pid.c 输出的是"位置式"PID：out = kp*e + ki*∫e + kd*de/dt
 * 但 encoder_motor.c 里是  pulse = current_pulse + out  （累加）
 * 所以累加之后 P 项实际变成了积分器，等效积分增益：
 *
 *      Ki(等效) = kp / T = kp / 0.05 = 20 * kp    [1/s]
 *
 * 现在 kp = 2.0 -> Ki = 40 /s。
 * 标定依据：满占空比输出轴约 12~14 rps（12.4V 实测飞车读数 13.94），
 * 电机增益 K ≈ 0.12 rps per %PWM，机械时间常数 τ ≈ 0.15 s，按二阶阻尼比
 * ζ = 1/(2*sqrt(K*Ki*τ)) 反解，Ki=40/s 时 ζ≈0.66，收敛约 0.6~0.9s，
 * 对 0.2 r/s 蠕行足够，也不会因为量化噪声来回摆。
 *
 * 教程里 JGB520 的 KP=63 不能照抄：那是配"200Hz 载波 + 满量程 1000"的旧结构，
 * 本工程是 20kHz + 满量程 100，量程差 10 倍，再叠加控制周期差异，
 * 两边数值没有可比性。要移植就按 Ki(等效) 这个物理量换算，别看数字。
 * 以后若把 encoder_motor.c 改成位置式（pulse = out），kp 要乘回 1/T。
 *
 * 想更快：2.0 -> 2.6 -> 3.2（ζ 会降到 0.5 以下，开始有超调）
 * 想更稳：2.0 -> 1.5 -> 1.2（低于 1.0 低速会显得"肉"）
 */
static const float s_pid_kp[MOTOR_COUNT] = { 2.0f, 2.0f, 2.0f, 2.0f };


/* ===== 失控 / 堵转保护 =====
 * 编码器线松了、插头氧化、A/B 相断一根，读数都会恒为 0。
 * 此时 PID 的误差恒等于设定值，累加器一路涨到满量程，
 * 电机满速飞车且没有任何反馈能把它拉回来（11-30 就踩过一次）。
 *
 * 判据必须同时满足两条，缺一不可：
 *   1) 转速连续低于阈值
 *   2) AND 累加器已经给出足够大的 PWM（> MOTOR_STALL_PWM_PCT% 满量程）
 *
 * 【为什么必须有第 2 条】低速蠕行时"给了 PWM 但转速还是 0"是正常现象：
 * 静摩擦没突破之前轮子本来就不转，而 PID 正在从助推值往上爬。
 * 如果只看"1 秒不转"就停机，会把正常起步误判成故障——这正是
 * "上电动一下就永久不动"的直接原因。只有 PWM 都推到 40% 以上还不转，
 * 才是真的堵转 / 编码器失效。
 *
 * 时间放宽到 2s：给 PID 留出从 5% 爬到 40% 的时间（Ki=40/s，误差恒 0.2
 * 时每拍加 0.4%，约 90 拍才到 40%，所以这里也要配合第 2 条一起看，
 * 实际上不会真的等 2s——PWM 一超过 40% 就开始计数）。
 */
#define MOTOR_STALL_RPS       0.05f   /* 低于此转速视为"没转起来" */
#define MOTOR_STALL_PWM_PCT   40      /* 累加器超过满量程的 40% 才算"给足了电" */
#define MOTOR_STALL_TICKS     40      /* 40 * 50ms = 2s */

volatile uint8_t motor_stall_flag[MOTOR_COUNT] = { 0, 0, 0, 0 };
static uint16_t  s_stall_cnt[MOTOR_COUNT] = { 0, 0, 0, 0 };


/**
 * @brief 由电机对象指针反查通道下标
 */
static int motor_index_of(EncoderMotorObjectTypeDef *self)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        if (motors[i] == self) {
            return i;
        }
    }
    return 0;
}


/**
 * @brief 设置电机速度  -100 ~ 100
 * @param self 编码器电机对象
 * @param pulse 新的PWM值, -100~100, 对应正反转0~100%转速 (20kHz 载波, ARR=99)
 * @retval None.
 */
static void motor_set_pulse(EncoderMotorObjectTypeDef *self, int pulse)
{
    const MotorHw_t *hw = &s_hw[motor_index_of(self)];

    if (pulse > 0) {                    /* 正转: IN1 = PWM, IN2 = 0 */
        __HAL_TIM_SET_COMPARE(hw->pwm_rev_tim, hw->pwm_rev_ch, 0);
        __HAL_TIM_SET_COMPARE(hw->pwm_fwd_tim, hw->pwm_fwd_ch, (uint32_t)pulse);
    } else if (pulse < 0) {             /* 反转: IN1 = 0, IN2 = PWM */
        __HAL_TIM_SET_COMPARE(hw->pwm_fwd_tim, hw->pwm_fwd_ch, 0);
        __HAL_TIM_SET_COMPARE(hw->pwm_rev_tim, hw->pwm_rev_ch, (uint32_t)(-pulse));
    } else {                            /* 停止 */
        __HAL_TIM_SET_COMPARE(hw->pwm_fwd_tim, hw->pwm_fwd_ch, 0);
        __HAL_TIM_SET_COMPARE(hw->pwm_rev_tim, hw->pwm_rev_ch, 0);
    }
}


/**
 * @brief 采样一次编码器并累加总计数
 * @note  四个编码器定时器都设成 ARR = 0xFFFF，所以读低 16 位做差值，
 *        正向溢出 / 反向溢出都能被 int16_t 差值自动吃掉，不需要溢出中断。
 */
static void encoder_sample(int idx)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(s_hw[idx].enc_tim);
    int16_t  delta = (int16_t)(now - (uint16_t)s_enc_last[idx]);

    s_enc_last[idx]  = (int16_t)now;

    if (s_enc_invert[idx]) {          /* 方向反了的那一路在这里取反 */
        delta = (int16_t)(-delta);
    }
    s_enc_total[idx] += delta;
}


/**
 * @brief 电机初始化
 * @detials 初始化四路电机对象、PWM 输出、编码器接口以及 50ms 控制节拍
 * @retval None.
 */
void motor_init(void)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        EncoderMotorObjectTypeDef *m = motors[i];

        encoder_motor_object_init(m);          /* 初始化结构体 */
        m->ticks_overflow = 0;                 /* 不再使用计数溢出中断 */
        m->set_pulse = motor_set_pulse;        /* 输出接口 */

        /*********************************************
         * 电机型号参数（MG310 霍尔编码器版）
         * 换电机时改这里，或换成 encoder_motor.h 里
         * 对应的 MOTOR_xxx_* 宏
         **********************************************/
        m->rps_limit        = MOTOR_MG310_RPS_LIMIT;
        m->ticks_per_circle = MOTOR_MG310_TICKS_PER_CIRCLE;
        m->pulse_deadzone   = MOTOR_MG310_PULSE_DEADZONE;
        /* PWM 满量程由定时器 ARR 派生（ARR=99 -> 满量程 100），不要写死。
         * 四路 PWM 定时器 TIM1/TIM9/TIM10/TIM11 的 ARR 必须一致，
         * 改载波频率时只要 tim.c 四处一起改，这里自动跟上，
         * 避免"改了 ARR 忘了改 MOTOR_PWM_MAX"导致满速/半速的隐性 bug。 */
        m->pulse_max        = (int)__HAL_TIM_GET_AUTORELOAD(&htim1) + 1;
        m->start_boost      = MOTOR_MG310_START_BOOST;  /* 起步助推，克服静摩擦 */
        /* 助推值是直接写进 CCR 的，超过满量程会写出非法占空比，这里夹一下 */
        if (m->start_boost > (float)m->pulse_max) {
            m->start_boost = (float)m->pulse_max;
        }
        m->pid_controller.kp = s_pid_kp[i];             /* 逐路不同的比例增益，见上面的数组 */
        m->pid_controller.ki = MOTOR_MG310_PID_KI;
        m->pid_controller.kd = MOTOR_MG310_PID_KD;

        s_enc_last[i]  = 0;
        s_enc_total[i] = 0;
        s_stall_cnt[i] = 0;
        motor_stall_flag[i] = 0;
    }

    /* ---- 电机控制 PWM 输出 ---- */
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_ENABLE(&htim1);
    __HAL_TIM_MOE_ENABLE(&htim1);              /* 高级定时器 TIM1 必须开主输出 */

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);  /* M2 IN2  PE9  */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);  /* M2 IN1  PE11 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);  /* M1 IN2  PE13 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);  /* M1 IN1  PE14 */

    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);  /* M3 IN1  PE5  */
    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);  /* M3 IN2  PE6  */

    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1); /* M4 IN2  PB8  */
    HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1); /* M4 IN1  PB9  */

    /* ---- 四个编码器接口 ---- */
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL); /* M1 PA0/PA1  */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL); /* M2 PA15/PB3 */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); /* M3 PB4/PB5  */
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); /* M4 PB6/PB7  */

    /* ---- 50ms 控制节拍 ---- */
    /* 需要每个周期计算一次编码器增量来获取速度。
     * 周期值见 motor_porting.h 的 MOTOR_CTRL_ARR / MOTOR_CTRL_PERIOD_S，
     * 二者必须和 tim.c 里 MX_TIM6_Init() 的 Period 一致。 */
    __HAL_TIM_SET_PRESCALER(&htim6, 83);              /* TIM6 在 APB1，定时器时钟 84MHz，84 分频 == 1MHz */
    __HAL_TIM_SET_AUTORELOAD(&htim6, MOTOR_CTRL_ARR); /* 1MHz == 1us/cycle, 50000us == 50ms */
    __HAL_TIM_SET_COUNTER(&htim6, 0);                 /* 清除计数 */
    __HAL_TIM_CLEAR_IT(&htim6, TIM_IT_UPDATE);  /* 清除更新中断 */
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE); /* 开启更新中断 */
    __HAL_TIM_ENABLE(&htim6);                   /* 启动定时器 */
}


/**
 * @brief 同时设置四路电机目标转速
 */
void motor_set_speed_all(float rps)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        encoder_motor_set_speed(motors[i], rps);
    }
}


/**
 * @brief 四路电机立即停转
 */
void motor_stop_all(void)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        encoder_motor_set_speed(motors[i], 0.0f);
        motors[i]->pid_controller.output = 0.0f;
        motors[i]->pid_controller.previous_0_err = 0.0f;
        motors[i]->pid_controller.previous_1_err = 0.0f;
        motors[i]->current_pulse = 0.0f;
        /* 转速状态也要清零：否则停车后 rps 还留着上一次的读数，
         * 紧接着重新下发速度指令时 encoder_motor_set_speed() 里的
         * "当前是否静止"判断会不成立，起步助推不触发 -> 车起不来。
         * （boost 判据已改成 |rps|<0.05 且 |current_pulse|<1，见 encoder_motor.c） */
        motors[i]->rps = 0.0f;
        motors[i]->tps = 0.0f;
        s_stall_cnt[i] = 0;
        motor_set_pulse(motors[i], 0);
    }
}


/**
  * @brief 定时器6的中断处理函数
  * @note  MOTOR_CTRL_PERIOD_S 一次，依次完成四路电机的测速 + PID 控制 + 堵转判定
  * @retval None.
  */
void TIM6_DAC_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&htim6, TIM_FLAG_UPDATE) != RESET) { /* 定时器更新中断 */
        __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);          /* 清除更新中断标志 */

        for (int i = 0; i < MOTOR_COUNT; ++i) {
            encoder_sample(i);                                            /* 读取编码器增量 */
            encoder_update(motors[i], MOTOR_CTRL_PERIOD_S, s_enc_total[i]); /* 更新计算电机速度 */
            encoder_motor_control(motors[i], MOTOR_CTRL_PERIOD_S);        /* 更新 PID 速度控制 */

            /* ---- 堵转 / 编码器失效保护 ----
             * 条件 = (有目标) AND (转速≈0) AND (PWM 已给到 40% 以上)
             * 最后一条是关键：低速起步时"PWM 很小且暂时不转"是正常的，
             * 只看"不转"会把正常爬升误停机。 */
            {
                float pwm_abs   = motors[i]->current_pulse;
                float pwm_limit = (float)motors[i]->pulse_max * (float)MOTOR_STALL_PWM_PCT / 100.0f;

                if (pwm_abs < 0.0f) {
                    pwm_abs = -pwm_abs;
                }

                if (motors[i]->enabled != 0 &&
                    motors[i]->rps > -MOTOR_STALL_RPS && motors[i]->rps < MOTOR_STALL_RPS &&
                    pwm_abs > pwm_limit) {
                    if (s_stall_cnt[i] < MOTOR_STALL_TICKS) {
                        s_stall_cnt[i]++;
                    }
                    if (s_stall_cnt[i] >= MOTOR_STALL_TICKS) {
                        encoder_motor_set_speed(motors[i], 0.0f);
                        motors[i]->current_pulse = 0.0f;
                        motors[i]->pid_controller.output = 0.0f;
                        motors[i]->pid_controller.previous_0_err = 0.0f;
                        motors[i]->pid_controller.previous_1_err = 0.0f;
                        motor_set_pulse(motors[i], 0);
                        motor_stall_flag[i] = 1;   /* 交给主循环打印，中断里不做 printf */
                    }
                } else {
                    s_stall_cnt[i] = 0;
                }
            }
        }
    }
}
