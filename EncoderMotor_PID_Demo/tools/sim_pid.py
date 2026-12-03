#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线验证 motor_porting.c / encoder_motor.c 的闭环参数是否合理。

复刻的是固件里的真实结构，不是"教科书 PID"：
  pid.c            : out = kp*e + ki*e*T + kd*(e - 2e1 + e2)/T
  encoder_motor.c  : current_pulse += out            (累加，关键)
                     实际输出 = (|pulse|<dz) ? 0 : (int)pulse
                     current_pulse 保留小数（不取整）
                     助推只维持 BOOST_TICKS 个周期，到期置为前馈值 u_ff
  编码器           : 量化到整数计数，1 计数 = 1/(T*1040) rps，一阶滤波 0.9/0.1
  电机             : 一阶惯性 K/(tau*s+1)，K=0.12 rps/%PWM

用法: python sim_pid.py
"""

TICKS = 1040.0
K_MOTOR = 0.12      # rps per %PWM（12.4V 满占空比约 12~14 rps）
TAU = 0.15          # s，机械时间常数
PULSE_MAX = 100
DEADZONE = 1
BOOST = 11.0
BOOST_TICKS = 1     # MOTOR_START_BOOST_TICKS：只踢 1 拍（50ms）
RPS_LIMIT = 12.0
TARGET = 0.2
T_SIM = 3.0


def simulate(T, kp, ki, kd, target=TARGET, boost=BOOST, boost_ticks=BOOST_TICKS, handoff=True):
    n = int(T_SIM / T)
    w = 0.0            # 真实转速
    cur = 0.0          # current_pulse（float 累加器）
    u_out = 0          # 上一步真正作用到电机的 PWM
    e1 = e2 = 0.0
    total = 0.0
    last = 0.0
    tps = 0.0
    rps = 0.0
    bt = 0             # 剩余助推周期

    # 起步助推：仅当静止且无残留输出（边沿判据）
    if abs(rps) < 0.05 and abs(cur) < 1.0:
        cur = boost if target > 0 else -boost
        bt = boost_ticks

    ff = target * PULSE_MAX / RPS_LIMIT     # 稳态前馈

    log = []
    for i in range(n):
        # 1) 电机按上一步 PWM 响应（一阶惯性）
        w += (K_MOTOR * u_out - w) * min(1.0, T / TAU)
        if w < 0.0:
            w = 0.0

        # 2) 编码器：量化到整数计数 -> 增量/T -> 一阶滤波
        total += round(w * TICKS * T)
        delta = total - last
        last = total
        tps = delta / T * 0.9 + tps * 0.1
        rps = tps / TICKS

        # 3) PID 始终更新（复刻 pid.c 公式）
        err = target - rps
        out = kp * err + ki * err * T + kd * (err - 2 * e1 + e2) / T
        e2, e1 = e1, err

        # 4) encoder_motor_control：助推期固定输出助推值，其余走累加
        if bt > 0:
            bt -= 1
            pulse = boost if target > 0 else -boost
            # 预置下一期的累加器起点：还有助推就继续，到期交棒前馈
            cur = pulse if (bt > 0 or not handoff) else ff
        else:
            pulse = cur + out
            pulse = min(PULSE_MAX, max(-PULSE_MAX, pulse))
            cur = pulse
        u_out = 0 if -DEADZONE < pulse < DEADZONE else int(pulse)
        log.append((i * T, rps, cur, u_out))
    return log


def report(name, log, T):
    tail = log[-int(0.5 / T):]
    r = [x[1] for x in tail]
    p = [abs(x[2]) for x in tail]
    peak = max(x[1] for x in log)
    settle = None
    for k in range(len(log)):
        if all(abs(x[1] - TARGET) < 0.15 * TARGET for x in log[k:]):
            settle = log[k][0]
            break
    print(name)
    print(f"  rps 稳态  : {min(r):.3f} ~ {max(r):.3f}   平均 {sum(r)/len(r):.3f}"
          f"   峰峰 {max(r)-min(r):.3f} ({(max(r)-min(r))/TARGET*100:.0f}% 目标)")
    print(f"  PWM 稳态  : {min(p):.1f} ~ {max(p):.1f}   平均 {sum(p)/len(p):.1f}")
    print(f"  峰值超调  : {peak:.3f} rps ({(peak/TARGET-1)*100:+.0f}%)")
    print(f"  收敛(±15%): {('%.2f s' % settle) if settle is not None else '未收敛 / 持续振荡'}")
    print()


print(f"目标 {TARGET} r/s")
print(f"量化台阶: T=10ms -> {1/(0.01*TICKS):.4f} rps    T=50ms -> {1/(0.05*TICKS):.4f} rps\n")
report("A 旧参数  T=10ms kp=0.6 ki=0.08 kd=0.06 助推15/踢1拍/不交棒（改动前）",
       simulate(0.01, 0.6, 0.08, 0.06, boost=15.0, boost_ticks=1, handoff=False), 0.01)
report("B 新参数  T=50ms kp=2.0 ki=0    kd=0   助推11/踢1拍/交棒前馈（改动后）",
       simulate(0.05, 2.0, 0.0, 0.0), 0.05)
report("C 保守    T=50ms kp=1.5 ki=0    kd=0   助推11/踢1拍/交棒",
       simulate(0.05, 1.5, 0.0, 0.0), 0.05)
report("D 激进    T=50ms kp=3.2 ki=0    kd=0   助推11/踢1拍/交棒",
       simulate(0.05, 3.2, 0.0, 0.0), 0.05)
report("E 对照    T=50ms kp=2.0 ki=0    kd=0   助推20/踢1拍/不交棒",
       simulate(0.05, 2.0, 0.0, 0.0, boost=20.0, boost_ticks=1, handoff=False), 0.05)
