/**
 * @file encoder_motor.c
 * @author Lu Yongping (Lucas@hiwonder.com)
 * @brief 编码器电机硬件无关代码
 * @version 0.1
 * @date 2023-07-12
 *
 * @copyright Copyright (c) 2023
 *
 */


#include "encoder_motor.h"

/**
 * @brief 编码器电机速度测量更新
 * @detials
 * @param self 编码器电机对象指针
 * @param period 当前更新距离上次更新的时间间隔(更新周期), 单位 sec
 * @param counter 编码器当前计数值
 * @retval None.
*/
void encoder_update(EncoderMotorObjectTypeDef *self, float period, int64_t counter)
{
    counter = counter + self->overflow_num * self->ticks_overflow; /* 总的计数值, 60000 根据实际设置的定时器溢出值 */
    int delta_count = counter - self->counter;
    self->counter = counter; /* 存储新的计数值 */
    self->tps = (float)delta_count / period * 0.9f + self->tps * 0.1f; /* 计算脉冲频率 */
    self->rps = self->tps / self->ticks_per_circle; /* 计算转速 单位rps, 转每秒 */
}

/**
 * @brief 编码器电机速度控制任务
 * @detials 编码器电机速度PID控制任务,需要定时指定以完成PID控制更新
 * @param self 编码器电机对象指针
 * @param period 当前更新距离上次更新的时间间隔(更新周期), 单位 sec
 * @retval None.
*/
void encoder_motor_control(EncoderMotorObjectTypeDef *self, float period) 
{
	float pulse = 0;
	float ff = 0;      /* 助推结束后的前馈占空比，放在函数头声明以兼容 C90 */

    /* 未使能 = 自由滑行：目标是 0 或刚上电时，完全不输出 PWM。
     * 否则 set_point = 0 时 PID 会把"零转速"当成目标执行，
     * 你用手推车它就反向出力抵抗，表现为"没发命令车自己动"。 */
    if (self->enabled == 0) {
        self->current_pulse = 0.0f;
        self->pid_controller.output = 0.0f;
        self->pid_controller.previous_0_err = 0.0f;
        self->pid_controller.previous_1_err = 0.0f;
        self->boost_ticks = 0;
        self->set_pulse(self, 0);
        return;
    }

    /* PID 始终更新：助推期内也让 PID 的误差/状态连续演进，
     * 否则助推结束的第一次计算会因为 previous_err = 0 而出现台阶。 */
    pid_controller_update(&self->pid_controller, self->rps, period);

    if (self->boost_ticks > 0) {
        /* ---------- 助推期：PWM 固定为助推值，PID 输出不叠加 ----------
         * 助推只负责"突破静摩擦"，有两个退出条件，谁先满足听谁的：
         *   1) 真的转起来了（|rps| 越过 MOTOR_BOOST_EXIT_RPS）
         *      -> 立刻交棒，负载轻就少踢一会儿，超调自然小；
         *   2) 超时（MOTOR_BOOST_TIMEOUT_TICKS）
         *      -> 兜底，防止编码器失效时一直满助推空转。
         *
         * 交棒值 = 维持目标速度所需的占空比 u_ff = target * pulse_max / rps_limit，
         * 但低速段电机是非线性的（静摩擦占主导），线性估算出来的 1.67%
         * 连粘滞阻力都克服不了，会立刻掉到 0。所以加 MOTOR_MIN_SUSTAIN_PWM
         * 下限兜住，宁可略微超速也不能停转——超速 PID 一两拍就修回来，
         * 停转则要重新突破静摩擦（表现为"一顿一顿"或干脆不转）。 */
        int moving = (self->rps > MOTOR_BOOST_EXIT_RPS) ||
                     (self->rps < -MOTOR_BOOST_EXIT_RPS);

        if (moving || --self->boost_ticks == 0) {
            ff = self->pid_controller.set_point * (float)self->pulse_max / self->rps_limit;
            if (ff > -MOTOR_MIN_SUSTAIN_PWM && ff < MOTOR_MIN_SUSTAIN_PWM) {
                ff = (self->pid_controller.set_point > 0.0f)
                     ? MOTOR_MIN_SUSTAIN_PWM : -MOTOR_MIN_SUSTAIN_PWM;
            }
            pulse = ff;
            self->current_pulse = ff;
            self->boost_ticks = 0;      /* 助推结束，之后走下面的 PID 累加分支 */
        } else {
            pulse = (self->pid_controller.set_point > 0.0f)
                    ? self->start_boost : -self->start_boost;
            self->current_pulse = pulse;
        }
    } else {
        pulse = self->current_pulse + self->pid_controller.output; /* 计算新的 PWM 值 */

        /* 对输出的 PWM 值进行限幅, 上限等于定时器 ARR+1 (200Hz: 1000, 20kHz: 100) */
        pulse = pulse > self->pulse_max ?  self->pulse_max : pulse;
        pulse = pulse < -self->pulse_max ? -self->pulse_max : pulse;
        self->current_pulse = pulse; /* 记录新的 PWM 值(保留小数, 否则低目标速度时增量会被截断为 0) */
    }

	 /* 设置新的PWM值且限制 PWM 的最小值, PWM过小电机只会发出嗡嗡声而不动 */
    self->set_pulse(self, (pulse > -self->pulse_deadzone && pulse < self->pulse_deadzone) ? 0 : (int)pulse);
}
/**
 * @brief 编码器电机设置PID控制目标速度
 * @param self self 编码器电机对象指针
 * @param rps 目标速度， 单位转每秒
 * @retval None.
 */
void encoder_motor_set_speed(EncoderMotorObjectTypeDef *self, float rps)
{
	rps = rps > self->rps_limit ? self->rps_limit : (rps < -self->rps_limit ? -self->rps_limit : rps); /* 对速度进行限幅 */
    self->pid_controller.set_point = rps; /* 设置 PID 控制器目标 */

    /* 目标≈0 就退出闭环（自由滑行，用手推车不反抗）；非零目标才进入闭环。
     * motor_stop_all() 也会走到这里，因此上电和停止后都是自由状态。 */
    self->enabled = (rps > 0.05f || rps < -0.05f) ? 1 : 0;

    /* 启动助推：减速电机的静摩擦远大于动摩擦，PID 从 0 慢慢爬升时可能一直
     * 卡在静摩擦区不转（表现为"用手拨一下轮子才转"）。
     * 这里在"从静止起步"的瞬间，直接把 PWM 预置一脚，
     * 让电机立刻越过静摩擦；之后 PWM 由 PID 在此基础上继续累加调节。
     * start_boost 为 0 时此逻辑不生效，完全靠 PID 自己爬。
     *
     * 【判据必须是"边沿"而不是"稳态"】
     * 原来只看 |rps| < 0.2，而低速目标（0.2 r/s）稳态时 rps 永远在 0.2 以内，
     * 于是每收到一条速度指令（手机 APP 连点、'?' 之后重发）都会把
     * current_pulse 强行打回助推值 —— 唯一有效的积分器被反复清零，
     * 表现就是"稳在 0.1 上下上不去，或一按就窜一下再掉回来"。
     *
     * 现在同时要求：
     *   1) 实际转速接近 0（|rps| < 0.05，约 2.6 个计数/50ms，高于量化噪声）
     *   2) 没有残留 PWM（|current_pulse| < 1）
     * 两条都满足才说明真的停在原地、需要助推一次；给出助推后 current_pulse
     * 立刻变成 start_boost，条件自然失效，不会重复触发。
     */
    if (self->enabled != 0 && self->start_boost > 0.0f &&
        self->rps > -0.05f && self->rps < 0.05f &&
        self->current_pulse > -1.0f && self->current_pulse < 1.0f) {
        self->current_pulse = (rps > 0.0f) ? self->start_boost : -self->start_boost;
        self->boost_ticks   = MOTOR_BOOST_TIMEOUT_TICKS;  /* 转起来会提前退出，这是超时兜底 */
    } else {
        self->boost_ticks   = 0;    /* 非起步场景（改速/反向）不助推，直接闭环 */
    }
}


/**
 * @breif 编码器电机对象初始化
 * @param self 编码器电机对象指针
 * @retval None.
*/
void encoder_motor_object_init(EncoderMotorObjectTypeDef *self)
{
    self->counter = 0;
    self->overflow_num = 0;
    self->tps = 0; 
    self->rps = 0;
    self->current_pulse = 0.0f;
    self->pulse_deadzone = 250;
    self->pulse_max = 1000;
    self->start_boost = 0.0f;        /* 默认不助推，由 porting 层按电机型号设置 */
    self->boost_ticks = 0;           /* 助推计时器，0=未启用 */
    self->enabled = 0;               /* 上电默认自由滑行，收到非零目标才闭环 */
	self->ticks_overflow = 0; 
    self->ticks_per_circle = 9999.0f; /* 电机输出轴旋转一圈产生的计数个数, 根据电机实际情况填写 */
	pid_controller_init(&self->pid_controller, 0, 0, 0);
}

