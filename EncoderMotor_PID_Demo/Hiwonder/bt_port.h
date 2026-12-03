/**
 * @file bt_port.h
 * @brief 外接蓝牙串口模块驱动（USART2：PD5 = TX, PD6 = RX）
 *
 * 接线（模块与 MCU 必须交叉）：
 *   蓝牙模块 TXD  ->  PD6  (USART2_RX)
 *   蓝牙模块 RXD  ->  PD5  (USART2_TX)
 *   蓝牙模块 VCC  ->  3.3V / 5V（按模块型号，HC-05 可 5V，JDY-31 用 3.3V）
 *   蓝牙模块 GND  ->  GND
 *
 * 指令（文本行，以 \r 或 \n 结尾，手机"蓝牙串口助手"APP 直接发）：
 *   1         快捷启动：四路电机按 BT_START_RPS 转动（最常用）
 *   0         快捷停止：四路立即停转
 *   S0.5      四路电机统一 0.5 r/s
 *   S-1.2     四路统一 -1.2 r/s（负数反转）
 *   M1 0.5    只改 1 号电机（M1~M4，分隔符可用 空格 / 逗号 / 冒号）
 *   STOP      四路立即停转（也接受单个 X）
 *   ?         查询四路实际转速与设定值
 *   指令不区分大小写。
 *
 * 每收到一条完整指令，都会回一行，格式固定为：
 *   RX:<你发的原文>  <结果>
 * 例如：
 *   RX:1  OK START 2.00 r/s
 *   RX:0  OK STOP
 *   RX:abc  error
 *   RX:?  M1:0.49 M2:0.51 M3:0.48 M4:0.50 set:2.00
 * 指令无效或缺少参数时，结果固定为 error。
 *
 * 注意：即使 APP 关闭了"发送新行"，只发一个 '1' 也能识别——
 *       bt_task() 里做了 BT_LINE_TIMEOUT_MS 的静默超时，超时即视为一条完整指令。
 */

#ifndef __BT_PORT_H_
#define __BT_PORT_H_

#include "main.h"

/* 蓝牙模块波特率
 * HC-05 / HC-06 / JDY-31 / AT-09 出厂默认基本都是 9600
 * 如果你的模块改过波特率，改这里即可（要和外设一致）
 */
#define BT_UART_BAUDRATE   9600

/* 发送单个 '1' 时四路电机的启动速度（r/s），按需要改这里
 * 2.0 -> 0.5，即原来的 1/4，起步更柔和
 */
#define BT_START_RPS       0.5f

/* 一行指令的静默超时（ms）：收到字节后超过这么久没有新字节，就把已收内容当完整指令 */
#define BT_LINE_TIMEOUT_MS 60

/* ======================== 单向模式开关 ========================
 * 0 = 只收不发：单片机收到指令只驱动电机，蓝牙口一个字节都不回
 * 1 = 每条指令回一行 RX:<原文>  <结果>
 *
 * 置 0 后 '?' 查询指令失去意义（没有回传通道了）；
 * 需要旁路确认就用 USART1（PA9, 115200）的 printf，它和蓝牙口互不影响。
 */
#define BT_REPLY_ENABLE    1   /* 调试期临时置 1：发指令能收到 RX:... 回执，便于判断链路 */

/* ======================== 调试输出开关 ========================
 * 打开后，蓝牙侧收到/发出的所有内容都会通过 printf 打到调试串口
 * （USART1 / PA9 / 电脑上的 COM13，波特率 115200），用于确认数据到底有没有进来。
 *
 * 调试完量产时把这两个都改成 0，可省掉这些打印。
 */
#define BT_DEBUG_ECHO      1   /* 1=在 PA9 打印收到的整行指令和发出的回复 */
#define BT_DEBUG_RAW_BYTE  0   /* 1=在 PA9 逐字节打印（含 HEX）；打印量大、占主循环，仅在需要时开 */

extern UART_HandleTypeDef huart2;

/**
 * @brief 初始化 PD5/PD6 上的 USART2 并开启接收中断
 * @note  必须在 MX_GPIO_Init() 和 motor_init() 之后调用
 *        （gpio.c 里 PD5/PD6 被 CubeMX 配成了模拟态，这里会覆盖回复用功能）
 */
void bt_init(void);

/**
 * @brief 蓝牙指令解析任务，需要在主循环里不停调用
 * @note  非阻塞，取出环形缓冲里的完整一行再解析执行
 */
void bt_task(void);

/**
 * @brief 查询蓝牙是否已经接管速度控制
 * @retval 1 = 收到过速度指令，主循环不应再覆盖设定值
 *         0 = 还没收到过，可以跑自动测试
 */
uint8_t bt_is_in_control(void);

/**
 * @brief 向蓝牙发送字符串（阻塞式，仅用于回执和小数据量上报）
 */
void bt_send_str(const char *s);

#endif /* __BT_PORT_H_ */
