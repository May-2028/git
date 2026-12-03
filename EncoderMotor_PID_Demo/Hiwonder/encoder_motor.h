/**
 * @file encoder_motor.h
 * @author Lu Yongping (Lucas@hiwonder.com)
 * @brief 编码器电机控制头文件, !!! 此文件已被修改用于编码电机测速示例 !!!
 * @version 0.1
 * @date 2023-05-12
 *
 * @copyright Copyright (c) 2023
 *
 */

#ifndef __ENCODER_MOTOR_H_
#define __ENCODER_MOTOR_H_

#include <stdint.h>
#include "pid.h"


/* 电机轴每转产生11个脉冲,  计数器在AB相上升下降沿均计数即计数值为脉冲数的4倍, 减速比为90.0。
 * 即电机输出轴每转一圈计数器计数值改变 11.0 * 4.0 * 90.0 = 3960
 */
#define MOTOR_JGB520_TICKS_PER_CIRCLE 3960.0f
#define MOTOR_JGB520_PID_KP  63.0f
#define MOTOR_JGB520_PID_KI  2.6f
#define MOTOR_JGB520_PID_KD  2.4f
#define MOTOR_JGB520_RPS_LIMIT 1.5f

/* 电机轴每转产生11个脉冲,  计数器在AB相上升下降沿均计数即计数值为脉冲数的4倍, 减速比为45.0:1。
 * 即电机输出轴每转一圈计数器计数值改变 11.0 * 4.0 * 45.0 = 1980
 */
#define MOTOR_JGB37_TICKS_PER_CIRCLE 1980.0f
#define MOTOR_JGB37_PID_KP  40.0f
#define MOTOR_JGB37_PID_KI  2.0f
#define MOTOR_JGB37_PID_KD  2.0f
#define MOTOR_JGB37_RPS_LIMIT 3.0f

/* 电机轴每转产生13个脉冲,  计数器在AB相上升下降沿均计数即计数值为脉冲数的4倍, 减速比为20.0:1。
 * 即电机输出轴每转一圈计数器计数值改变 13.0 * 4.0 * 20.0 = 1040
 */
#define MOTOR_JGA27_TICKS_PER_CIRCLE 1040.0f
#define MOTOR_JGA27_PID_KP  -36.0f
#define MOTOR_JGA27_PID_KI  -1.0f
#define MOTOR_JGA27_PID_KD  -1.0f
#define MOTOR_JGA27_RPS_LIMIT 6.0f 

/* 电机轴每转产生11个脉冲,  计数器在AB相上升下降沿均计数即计数值为脉冲数的4倍, 减速比为131.0:1。
 * 即电机输出轴每转一圈计数器计数值改变 11.0 * 4.0 * 131.0 = 5764
 */
#define MOTOR_JGB528_TICKS_PER_CIRCLE 5764.0f
#define MOTOR_JGB528_PID_KP  300.0f
#define MOTOR_JGB528_PID_KI  2.0f
#define MOTOR_JGB528_PID_KD  12.0f
#define MOTOR_JGB528_RPS_LIMIT 1.1f 

/* ===== MG310（GA25 结构，霍尔编码器版）=====
 * 编码器 13 线，AB 相 4 倍频（tim.c 里四个编码器都是 TIM_ENCODERMODE_TI12），
 * 减速比 1:20，即电机输出轴每转一圈计数器改变 13.0 * 4.0 * 20.0 = 1040。
 *
 * 【必须实测核对】码盘线数有 11 线 / 13 线两种版本，填错的后果是
 * 所有 rps 读数按比例偏（不是小误差，是 18%），随之 rps_limit、死区、
 * 助推值全部失准。标定方法：
 *   1) 断电，用手把输出轴（装轮子那端）顺时针整转 10 圈
 *   2) 发 '?' 或在调试口看 s_enc_total 的增量 Δ
 *   3) ticks_per_circle = Δ / 10
 *   实测 1040 说明是 13 线，880 说明是 11 线。
 * 现有依据：12.4V 满占空比飞车时读数 13.94 rps ≈ 836 rpm，
 * 与 12V/20:1 电机空载转速吻合，故判定 1040 正确。
 */
#define MOTOR_MG310_TICKS_PER_CIRCLE 1040.0f

/* ===== 速度环 PID 参数（低速蠕行标定）=====
 *
 * 【量纲必读】pid.c 是位置式输出（kp*e + ki*∫e + kd*de/dt），
 * 而 encoder_motor.c 里是 pulse += output 的累加结构，
 * 累加后 P 项变成了积分器，真实等效增益为：
 *
 *      Ki(等效) = kp / T          T = MOTOR_CTRL_PERIOD_S = 0.05s
 *      Kd(等效) = kd              （二阶差分累加后恰好还原成一阶微分）
 *
 * 所以 kp = 2.0 对应 Ki = 40 /s。标定依据：
 *   电机增益 K ≈ 0.12 rps/%PWM（12.4V 满占空比约 12~14 rps）
 *   机械时间常数 τ ≈ 0.15 s
 *   二阶阻尼比 ζ = 1 / (2*sqrt(K*Ki*τ)) = 1/(2*sqrt(0.12*40*0.15)) ≈ 0.66
 *   ζ≈0.66 收敛约 0.6~0.9s，无超调，适合 0.2 r/s 蠕行。
 *
 * 调参方向（改 kp 就够了，ki/kd 见下）：
 *   响应太肉（起不来、到不了目标）-> 2.0 提到 2.6 / 3.2
 *   来回摆或有超调            -> 2.0 降到 1.5 / 1.2
 *   某一路明显比别的快         -> 只改 motor_porting.c 里 s_pid_kp 对应那一位
 */
#define MOTOR_MG310_PID_KP  2.0f

/* KI 置 0：当前累加结构下 pid.c 的 integral = err*T 每周期重算、
 * 没有跨周期累加状态，等效 Ki = ki*T = 0.08*0.01 = 0.0008/s，
 * 比主积分（40/s）小 5 万倍，写多少都不起作用。留 0 避免误导。
 * （真正的积分作用来自被累加的 kp 项，见上面的量纲说明）
 * 若要恢复 ki，必须先把 pid.c 改成"积分累加 + 限幅"的写法。 */
#define MOTOR_MG310_PID_KI  0.0f

/* KD 置 0：当前公式 (e-2e₁+e₂)/T 是二阶差分，单周期输出被放大 1/T=20 倍，
 * 对编码器量化噪声（1 计数 = 0.019 rps）很敏感，而等效 Kd=kd 只有 0.06，
 * 相对 τ=0.15s 的机械惯性占比不到 2%，几乎没有阻尼作用——纯噪声放大器，关掉。
 * 真要加阻尼，kd 要到 1~3 量级，且必须先把微分换成标准式 (e[n]-e[n-1])/T。 */
#define MOTOR_MG310_PID_KD  0.0f

/* 速度设定上限（rps）。必须按"实际供电下、满占空比实测转速 × 0.85"标定：
 *   12.4V 实测满占空比 ≈ 13.9 rps -> 取 12.0
 * 原来写 5.0 是按 6V 估的，12.4V 下等于把可用量程砍掉 60%，
 * 用户发 S8 也只会被限到 5，且 PID 在 5 rps 处就"以为到顶了"。
 * 换电池/换电源必须重算这一个值。 */
#define MOTOR_MG310_RPS_LIMIT 12.0f

/* PWM 满量程参考值：20kHz 载波下 ARR = 99，满量程 = ARR+1 = 100。
 * 注意：实际运行值由 motor_init() 用 __HAL_TIM_GET_AUTORELOAD(&htim1)+1 派生，
 *       这个宏只是给人看的参考，改载波频率时改 tim.c 即可，不用动这里。
 *       （保留宏是因为 start_boost 等按"百分比"理解更直观） */
#define MOTOR_PWM_MAX 100

/* MG310 减速箱阻力小，PWM 死区比 520 电机小得多。
 * 1 = 只要有 1% 的 PWM 就输出。
 * 0.2 r/s 的稳态只占 1~2% 占空比（12.4V 下 0.12 rps/%），
 * 死区一旦设到 3 以上，电机每个控制周期都会被判"断电"，
 * 表现为走走停停 / 嗡嗡响不转。
 * 死区判定输出为 0 时，current_pulse 仍保留小数（不能归零），
 * 否则单周期增量 kp*e = 0.4 < 1 会被 (int) 截断，电机永远起不来。 */
#define MOTOR_MG310_PULSE_DEADZONE 1

/* ===== 启动助推（前馈）=====
 * 减速电机的静摩擦远大于动摩擦：PWM 从小到大慢慢爬时，电机可能一直卡在
 * 静摩擦区不转（表现为"用手拨一下轮子才转起来"）。
 * 这里在"从静止起步"的瞬间，直接把 PWM 预置到下面这个值，
 * 帮电机越过静摩擦，转起来后立刻交回 PID 做精细调节。
 *
 * 【取值必须按实测，不能按线性估算】
 * 12-01 实测结论：MG310 带小车负载，12.4V 供电，起转需要 15%~20% 占空比。
 * 曾经按"满占空比 14 rps 线性外推 0.2 r/s 只要 1.7%"把这里降到 11，
 * 结果轮子根本推不动（11% 的输出扭矩小于减速箱静摩擦 + 车重）。
 * 线性 K 只在中高速段成立，低速段被静摩擦完全支配，不能用。
 *
 * 当前取 15（实测能起转的下限）：
 *   起不来 / 只听到嗡嗡声 -> 加到 18（上限 20）
 *   起步明显窜一下       -> 说明负载轻，可以降到 13，但不建议低于 13
 *   填 0 = 关闭助推，低速下基本起不来
 *
 * 助推不再按固定时长计时，而是"转起来就退出"：
 * 见 MOTOR_BOOST_EXIT_RPS / MOTOR_BOOST_TIMEOUT_TICKS。
 * 负载重就多踢一会儿，负载轻立刻交棒，超调自然跟着变小。 */
#define MOTOR_MG310_START_BOOST 15.0f

/* 电机轴每转产生11个脉冲,  计数器在AB相上升下降沿均计数即计数值为脉冲数的4倍, 减速比为90.0。
 * 即电机输出轴每转一圈计数器计数值改变 11.0 * 4.0 * 90.0 = 3960
 */
#define MOTOR_DEFAULT_TICKS_PER_CIRCLE 3960.0f
#define MOTOR_DEFAULT_PID_KP  63.0f
#define MOTOR_DEFAULT_PID_KI  2.6f
#define MOTOR_DEFAULT_PID_KD  2.4f
#define MOTOR_DEFAULT_RPS_LIMIT 1.35f

typedef struct EncoderMotorObject EncoderMotorObjectTypeDef;

/* 助推退出转速：测得转速越过这个值就认为"已经转起来了"，立刻交棒给前馈。
 * 取目标的 40%（0.2 r/s -> 0.08），比量化噪声（0.019）高 4 倍，不会误判。 */
#define MOTOR_BOOST_EXIT_RPS    0.08f

/* 助推超时（控制周期数）：10 * 50ms = 500ms。
 * 正常情况下 15% 的助推 100~200ms 就能把轮子带起来，500ms 是兜底：
 * 万一编码器坏了、rps 永远读不到，也不能一直满助推空转。 */
#define MOTOR_BOOST_TIMEOUT_TICKS 10

/* ===== 稳态前馈下限（%）=====
 * 前馈按线性估算 u_ff = target * pulse_max / rps_limit：
 *   0.2 r/s -> 0.2 * 100 / 12 = 1.67%
 * 但电机在低速段是非线性的，1.67% 连减速箱的粘滞阻力都克服不了，
 * 会立刻掉速到 0（这正是"上电动一下就不动了"的直接原因之一）。
 * 实测参考（12-01）：0.15 r/s 稳态约 3%，0.2 r/s 约 4~5%。
 * 这里给一个 5% 的下限兜住，宁可略微超速也不能停转——
 * 超速的部分 PID 会在 1~2 拍内修回来，停转则要重新突破静摩擦。 */
#define MOTOR_MIN_SUSTAIN_PWM   5.0f

/**
 * @brief 编码器电机对象结构体
*/
struct EncoderMotorObject{
    int64_t counter;        /**< @brief 总计数值, 64bit 认为不会溢出 */
    int64_t overflow_num;   /**< @brief 溢出计数 */
    int32_t ticks_overflow; /**< @brief 计数溢出值 */
    float tps;              /**< @brief ticks per second 计数器频率 */
    float rps;              /**< @brief revolutions per second 输出轴转速 转每秒 */
    float current_pulse;    /**< @brief 当前输出的PWM值(累加器, 用 float 保存小数增量, 否则小目标速度会被截断成 0) */
    int pulse_deadzone;     /**< @brief PWM 死区, |输出| 小于此值时电机不给电 */
    int pulse_max;          /**< @brief PWM 满量程, 即定时器 ARR+1 (200Hz 时 1000, 20kHz 时 100) */
    PID_ControllerTypeDef pid_controller; /**< @brief PID 控制器 */
    uint8_t boost_ticks;    /**< @brief 助推剩余周期数, 0=助推已结束 */

    /** porting 可移植硬件接口 **/
    float ticks_per_circle; /**< @brief 电机输出轴旋转一圈产生的计数个数, 根据电机实际情况填写 */
	float rps_limit;  /**< @brief 电机地转速极限，一般会取比100% PWM占空比时地转速稍小的值以确保PID控制器对速度的控制 */
    float start_boost; /**< @brief 启动助推 PWM 值(0~pulse_max)，从静止起转瞬间预置，克服静摩擦；填 0 关闭 */
    uint8_t enabled;   /**< @brief 闭环使能：1=按 set_point 闭环控制；0=自由滑行(PWM 恒 0)，用手推车不会反抗 */
    /**
      * @brief 设置电机速度  -pulse_max ~ +pulse_max
      * @param self 编码器电机对象
      * @param pulse 新的PWM值, 范围 ±pulse_max, 对应正反转0~100%转速
      * @retval None.
      */
    void (*set_pulse)(EncoderMotorObjectTypeDef *self, int pulse);
};


/**
 * @breif 编码器电机对象初始化
 * @param self 编码器电机对象指针
 * @retval None.
*/
void encoder_motor_object_init(EncoderMotorObjectTypeDef *self);


/**
 * @brief 编码器电机速度测量更新
 * @detials
 * @param self 编码器电机对象
 * @param period 本次调用与上次调用的时间间隔，单位为秒
 * @param counter 编码器当前计数值
 * @retval None.
*/
void encoder_update(EncoderMotorObjectTypeDef *self, float period, int64_t new_counter);


/**
 * @brief 编码器电机速度控制任务
 * @detials 编码器电机速度PID控制任务,需要定时指定以完成PID控制更新
 * @param self 编码器电机对象
 * @param period 当前更新距离上次更新的时间间隔(更新周期), 单位 sec
 * @retval None.
*/
void encoder_motor_control(EncoderMotorObjectTypeDef *self, float period);


/**
 * @brief 编码器电机设置PID控制目标速度
 * @param rps 目标速度， 单位转每秒
 * @retval None.
*/
void encoder_motor_set_speed(EncoderMotorObjectTypeDef *self, float rps);

#endif

