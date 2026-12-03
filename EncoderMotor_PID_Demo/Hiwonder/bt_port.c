/**
 * @file bt_port.c
 * @brief 外接蓝牙串口模块驱动（USART2：PD5 = TX, PD6 = RX）
 *
 * 说明：
 *   1) 本文件完全独立，不修改 CubeMX 生成的 usart.c / gpio.c，
 *      自己完成 USART2 的时钟、GPIO(AF7)、NVIC 配置，重新生成代码不会丢。
 *   2) 接收用单字节中断 + 环形缓冲（生产者=中断，消费者=主循环），
 *      主循环里 bt_task() 取出一整行再解析，中断里不做任何耗时操作。
 *   3) 指令解析见 bt_port.h 文件头注释。
 */

#include "bt_port.h"
#include "motor_porting.h"
#include <string.h>
#include <stdio.h>

/* ======================== 内部变量 ======================== */

UART_HandleTypeDef huart2;

/* 接收环形缓冲：中断写 head，主循环读 tail，单生产单消费无需加锁 */
#define BT_RX_BUF_SIZE  128
static uint8_t           s_ring[BT_RX_BUF_SIZE];
static volatile uint16_t s_head = 0;
static volatile uint16_t s_tail = 0;
static uint8_t           s_rx_byte;          /* HAL 单字节接收的落点 */

/* 是否已被蓝牙接管速度（收到过速度指令就置 1） */
static volatile uint8_t  s_in_control = 0;


/* ======================== 内部函数 ======================== */

/**
 * @brief 解析一个十进制浮点数（不依赖 sscanf / atof，避免 microlib 浮点坑）
 * @param s   输入字符串，允许前导空格、正负号
 * @param out 解析结果
 * @retval 1 解析成功，0 没有有效数字
 */
static uint8_t bt_parse_float(const char *s, float *out)
{
    float   sign = 1.0f;
    float   val  = 0.0f;
    float   frac = 0.1f;
    uint8_t has_digit = 0;
    uint8_t has_dot   = 0;

    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (*s == '+') {
        s++;
    } else if (*s == '-') {
        sign = -1.0f;
        s++;
    }

    while (*s) {
        if (*s >= '0' && *s <= '9') {
            if (has_dot == 0) {
                val = val * 10.0f + (float)(*s - '0');
            } else {
                val += (float)(*s - '0') * frac;
                frac *= 0.1f;
            }
            has_digit = 1;
        } else if (*s == '.' && has_dot == 0) {
            has_dot = 1;
        } else {
            break;                              /* 遇到其它字符结束 */
        }
        s++;
    }

    if (has_digit == 0) {
        return 0;
    }
    *out = sign * val;
    return 1;
}


/**
 * @brief 跳过分隔符（空格、逗号、冒号、等号、制表符）
 */
static char *bt_skip_sep(char *s)
{
    while (*s == ' ' || *s == ',' || *s == ':' || *s == '=' || *s == '\t') {
        s++;
    }
    return s;
}


/**
 * @brief 执行一条完整指令
 */
/**
 * @brief 回一行给对端，格式固定：RX:<你发的原文>  <结果>
 * @note  BT_REPLY_ENABLE == 0 时整个函数是空操作，蓝牙 TX 一个字节都不发，
 *        PC 端拿到的就是"纯下发"的单向链路。
 */
static void bt_reply(const char *echo, const char *result)
{
#if BT_REPLY_ENABLE
    char buf[128];

    sprintf(buf, "RX:%s  %s\r\n", echo, result);

#if BT_DEBUG_ECHO
    /* 同时把回复内容打到调试串口，蓝牙和有线两个通道对照着看 */
    printf("[BT TX] RX:%s  %s\r\n", echo, result);
#endif

    bt_send_str(buf);
#else
    /* 单向模式：什么都不发。入参强制消费掉，避免 armcc 报 unused parameter */
    (void)echo;
    (void)result;
#endif
}


/**
 * @brief 执行一条完整指令
 * @note  每条指令都会回一行：RX:<原文>  <结果>
 *        指令无效或参数缺失统一回 error
 */
static void bt_handle_line(char *line)
{
    char  echo[24];
    char  buf[72];
    char *p;

    /* 先留一份原文用于回显（后面会就地转成大写） */
    strncpy(echo, line, sizeof(echo) - 1);
    echo[sizeof(echo) - 1] = '\0';

#if BT_DEBUG_ECHO
    /* 收到一整行指令，先打到调试串口，方便确认指令内容对不对 */
    printf("[BT RX] \"%s\"\r\n", echo);
#endif

    /* 统一转大写，方便关键字比较（数字和符号不受影响） */
    for (p = line; *p; ++p) {
        if (*p >= 'a' && *p <= 'z') {
            *p = (char)(*p - 32);
        }
    }

    /* ---- 快捷指令：单个数字 '1' 启动 / '0' 停止 ---- */
    if (line[0] >= '0' && line[0] <= '9' && line[1] == '\0') {
        if (line[0] == '1') {
            motor_set_speed_all(BT_START_RPS);      /* 四路按默认速度启动 */
            s_in_control = 1;
            sprintf(buf, "OK START %.2f r/s", BT_START_RPS);
            bt_reply(echo, buf);
        } else if (line[0] == '0') {
            motor_stop_all();
            s_in_control = 1;
            bt_reply(echo, "OK STOP");
        } else {
            bt_reply(echo, "error");
        }
        return;
    }

    /* ---- 停止：STOP 或 X ---- */
    if (strncmp(line, "STOP", 4) == 0 || line[0] == 'X') {
        motor_stop_all();
        s_in_control = 1;
        bt_reply(echo, "OK STOP");
        return;
    }

    /* ---- 查询状态 ---- */
    if (line[0] == '?') {
        sprintf(buf, "M1:%.2f M2:%.2f M3:%.2f M4:%.2f set:%.2f",
                motor1.rps, motor2.rps, motor3.rps, motor4.rps,
                motor1.pid_controller.set_point);
        bt_reply(echo, buf);
        return;
    }

    /* ---- 单路：M1~M4 ---- */
    if (line[0] == 'M' && line[1] >= '1' && line[1] <= '4') {
        int   idx = line[1] - '1';
        float v;

        if (bt_parse_float(bt_skip_sep(&line[2]), &v) != 0) {
            encoder_motor_set_speed(motors[idx], v);
            s_in_control = 1;
            sprintf(buf, "OK M%d=%.2f", idx + 1, v);
            bt_reply(echo, buf);
        } else {
            bt_reply(echo, "error");
        }
        return;
    }

    /* ---- 四路统一：S0.5 / SPEED0.5 ---- */
    if (line[0] == 'S') {
        char *arg = bt_skip_sep(&line[1]);
        float v;

        if (strncmp(line, "SPEED", 5) == 0) {
            arg = bt_skip_sep(&line[5]);
        }
        if (bt_parse_float(arg, &v) != 0) {
            motor_set_speed_all(v);
            s_in_control = 1;
            sprintf(buf, "OK S=%.2f", v);
            bt_reply(echo, buf);
        } else {
            bt_reply(echo, "error");
        }
        return;
    }

    /* ---- 其它：指令无效 ---- */
    bt_reply(echo, "error");
}


/* ======================== 对外接口 ======================== */

void bt_init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 时钟：GPIOD + USART2 */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    /* PD5 -> USART2_TX, PD6 -> USART2_RX, 复用功能 AF7
     * RX 打开内部上拉：模块未上电或线松时不会一直收到 0x00 假数据
     */
    GPIO_InitStruct.Pin       = GPIO_PIN_5 | GPIO_PIN_6;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* USART2：8N1，无硬件流控
     * 注意 HAL 会自动按 APB1(42MHz) 算出 BRR，不用手算
     */
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = BT_UART_BAUDRATE;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }

    /* 优先级 1，低于 TIM6(0) 的 50ms 控制节拍，保证 PID 不被串口抢占 */
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    /* 启动单字节中断接收，之后每收一个字节在回调里续一次 */
    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);

#if BT_DEBUG_ECHO
    /* 开机自报家门：在 COM13 上看到这一行，就说明 USART2 初始化成功了 */
    printf("[BT] USART2 ready: PD5=TX PD6=RX, %d 8N1, debug echo ON\r\n",
           BT_UART_BAUDRATE);
#endif
}


void bt_task(void)
{
    static char     line[40];
    static uint8_t  len = 0;
    static uint32_t last_byte_tick = 0;
    uint8_t budget = 16;      /* 每轮最多处理 16 字节 */

    /* budget 限制很关键：调试打印每个字节约占 1.4ms（115200），
     * 如果 HC-06 一直往这灌数据（接线悬空收噪声、波特率不匹配收乱码），
     * 不限量的话主循环会一直卡在下面的 while 里，printf 把它彻底占满，
     * 表现就是"连 set: 那行都不输出了"。加个上限让它每轮都能喘口气。 */
    while (s_tail != s_head && budget > 0) {
        char c = (char)s_ring[s_tail];

        budget--;
        s_tail = (uint16_t)((s_tail + 1) % BT_RX_BUF_SIZE);
        last_byte_tick = HAL_GetTick();

#if BT_DEBUG_RAW_BYTE
        /* 逐字节打印到调试串口：能确认数据到底有没有从 HC-06 进到 PD6 */
        if (c == '\r') {
            printf("[BT] <CR>\r\n");
        } else if (c == '\n') {
            printf("[BT] <LF>\r\n");
        } else if (c >= 0x20 && c < 0x7F) {
            printf("[BT] 0x%02X '%c'\r\n", (unsigned char)c, c);
        } else {
            printf("[BT] 0x%02X\r\n", (unsigned char)c);
        }
#endif

        if (c == '\r' || c == '\n') {
            if (len > 0) {                      /* 空行忽略 */
                line[len] = '\0';
                len = 0;
                bt_handle_line(line);
            }
        } else if (len < (uint8_t)(sizeof(line) - 1)) {
            line[len++] = c;
        } else {
            len = 0;                            /* 超长直接丢弃，重新收 */
        }
    }

    /* 静默超时：有些蓝牙串口 APP 关闭了"发送新行"，只发一个 '1' 不会带 \r\n，
     * 这里在最后收到字节后 BT_LINE_TIMEOUT_MS 内没有新字节，就当成一条完整指令 */
    if (len > 0 && (HAL_GetTick() - last_byte_tick) > BT_LINE_TIMEOUT_MS) {
        line[len] = '\0';
        len = 0;
        bt_handle_line(line);
    }
}


uint8_t bt_is_in_control(void)
{
    return s_in_control;
}


void bt_send_str(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}


/* ======================== 中断入口 / HAL 回调 ======================== */

/**
 * @brief USART2 中断入口
 * @note  CubeMX 生成的 stm32f4xx_it.c 里没有这个函数（.ioc 没开 USART2），
 *        所以放在本文件里。如果以后在 CubeMX 里勾上 USART2，
 *        要记得把那边生成的同名函数删掉，否则重复定义链接报错。
 */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}


/**
 * @brief 单字节接收完成：入环形缓冲并立刻续开下一次接收
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        uint16_t next = (uint16_t)((s_head + 1) % BT_RX_BUF_SIZE);

        if (next != s_tail) {                   /* 未满才写，满了丢新字节 */
            s_ring[s_head] = s_rx_byte;
            s_head = next;
        }
        HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
    }
}


/**
 * @brief 串口错误（溢出/噪声/帧错）：清标志后重新开启接收，避免接收死锁
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
    }
}
