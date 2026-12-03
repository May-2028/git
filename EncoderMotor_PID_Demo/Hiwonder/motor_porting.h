/**
 * @file motor_porting.h
 * @brief 四路编码器电机（MG310 + YX-4055AM）硬件适配层对外接口
 */

#ifndef __MOTOR_PORTING_H_
#define __MOTOR_PORTING_H_

#include "encoder_motor.h"

/* 电机总数 */
#define MOTOR_COUNT 4

/* ==================== 控制节拍（测速 + PID 周期）====================
 * 这两个值必须成对改，且和 tim.c 里 MX_TIM6_Init() 的 Period 保持一致：
 *   T = (PSC+1) * (ARR+1) / 84MHz = 84 * (50000+1) / 84e6 = 50.001 ms
 *
 * 【为什么是 50ms 而不是原来的 10ms】
 * 测速分辨率 = 1 个计数对应的转速 = 1 / (T * ticks_per_circle)
 *   T=10ms : 1/(0.01*1040) = 0.0962 rps   <- 目标 0.2 r/s 只有 2.08 个计数！
 *   T=50ms : 1/(0.05*1040) = 0.0192 rps   <- 0.2 r/s 有 10.4 个计数
 *
 * MG310 输出轴 1040 计数/圈，10ms 采样下目标 0.2 r/s 落在 1~2 个计数之间，
 * 反馈只能取 0.096 / 0.192 两个值（现场读到的 0.10~0.19 正是这两格），
 * 误差信号本身只有 ±1 LSB，此时 KP 调到多少都会抖。
 * 拉到 50ms 后分辨率降到目标的 10%，PID 才有可用的误差梯度。
 *
 * 【连带影响】PID 的实际积分增益 Ki = KP / T，改 T 必须按比例改 KP：
 *   10ms + KP=0.6  <=>  50ms + KP=3.0 （保持 Ki=60/s 不变）
 * ================================================================= */
#define MOTOR_CTRL_PERIOD_S   0.05f     /* PID / 测速周期，单位秒 */
#define MOTOR_CTRL_ARR        50000U    /* TIM6 自动重装值，对应 50ms @ PSC=83 */

/* 四路电机对象 */
extern EncoderMotorObjectTypeDef motor1;
extern EncoderMotorObjectTypeDef motor2;
extern EncoderMotorObjectTypeDef motor3;
extern EncoderMotorObjectTypeDef motor4;

/* 便于 for 循环遍历，motors[0] = 1 号电机 */
extern EncoderMotorObjectTypeDef *const motors[MOTOR_COUNT];

/* 堵转 / 编码器失效故障标志：某一路被保护停机后置 1，重新下发速度指令前一直保持。
 * 由主循环读取打印，中断里只置位不做 printf（串口太慢，会拖垮 50ms 节拍）。 */
extern volatile uint8_t motor_stall_flag[MOTOR_COUNT];

/**
 * @brief 初始化四路电机（对象、PWM、编码器、50ms 控制节拍）
 * @note  必须在 MX_TIMx_Init() 全部执行完之后调用
 */
void motor_init(void);

/**
 * @brief 同时设置四路电机的目标转速
 * @param rps 目标转速（转每秒），正数正转、负数反转，内部按 rps_limit 限幅
 */
void motor_set_speed_all(float rps);

/**
 * @brief 四路电机立即停转（目标速度清零并清 PWM）
 */
void motor_stop_all(void);

#endif /* __MOTOR_PORTING_H_ */
