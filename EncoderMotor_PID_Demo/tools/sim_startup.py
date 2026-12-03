#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
验证"上电能不能起转"，重点是低速段的静摩擦死区。

sim_pid.py 用的是纯线性一阶模型，无法复现"PWM 给到 11% 但轮子就是不动"。
这里加 Coulomb 静摩擦：
    |PWM| < STATIC_FRICTION (静止时)  -> 电机不产生扭矩，轮子纹丝不动
    |PWM| < KINETIC_FRICTION (转动中) -> 自由减速
依据 12-01 实测：12.4V 带小车负载，起转需要 15%~20% 占空比。

对比两个版本：
  A 已烧入版本 : boost=11 固定 1 拍(50ms)，前馈 1.67%，堵转保护 1s
  B 修正版本   : boost=15 转起来就退出(超时500ms)，前馈下限 5%，堵转保护 40%/2s
"""

TICKS = 1040.0
K_MOTOR = 0.12      # rps per %PWM（中高速段）
TAU = 0.15          # s，机械时间常数
PULSE_MAX = 100
DEADZONE = 1
RPS_LIMIT = 12.0
TARGET = 0.2

STATIC_FRICTION = 15.0    # %PWM，静止时突破需要的占空比（12-01 实测）
KINETIC_FRICTION = 4.0    # %PWM，转动中能维持的最小占空比


def simulate(boost, mode, sustain_min, t_sim=4.0, T=0.05,
             stall_ticks=20, stall_pwm_pct=None):
    """
    mode: 'fixed' = 固定 boost_ticks 拍后交棒；'moving' = 转起来就交棒
    stall_pwm_pct: None=只要不转就计数（旧逻辑）；数值=需要 PWM 超过该百分比才计数
    """
    n = int(t_sim / T)
    w = 0.0
    cur = 0.0
    u_out = 0
    e1 = e2 = 0.0
    total = 0.0
    last = 0.0
    tps = 0.0
    rps = 0.0
    kp = 2.0

    # 起步：静止 + 无残留 -> 触发助推
    cur = boost
    bt = 10 if mode == 'moving' else 1

    stall_cnt = 0
    stalled_at = None
    enabled = True          # 保护停机后置 0，与固件 enabled 语义一致
    log = []

    for i in range(n):
        # --- 电机：带静摩擦 ---
        thr = KINETIC_FRICTION if abs(w) > 0.02 else STATIC_FRICTION
        if abs(u_out) >= thr:
            w += (K_MOTOR * u_out - w) * min(1.0, T / TAU)
        else:
            w -= w * min(1.0, T / (TAU * 1.5))     # 自由减速
        if w < 0:
            w = 0.0

        if not enabled:
            # 固件行为：enabled=0 时每拍强制 current_pulse=0 并 set_pulse(0)
            cur = 0.0
            u_out = 0

        # --- 编码器量化 + 滤波 ---
        total += round(w * TICKS * T)
        d = total - last
        last = total
        tps = d / T * 0.9 + tps * 0.1
        rps = tps / TICKS

        # --- PID 恒更新 ---
        err = TARGET - rps
        out = kp * err
        e2, e1 = e1, err

        # --- 控制 ---
        if bt > 0:
            moving = abs(rps) > 0.08
            if mode == 'fixed':
                bt -= 1
                if bt == 0:
                    ff = TARGET * PULSE_MAX / RPS_LIMIT
                    if abs(ff) < sustain_min:
                        ff = sustain_min
                    cur = ff
                    pulse = ff
                else:
                    pulse = boost
                    cur = boost
            else:
                if moving or (bt := bt - 1) == 0:
                    ff = TARGET * PULSE_MAX / RPS_LIMIT
                    if abs(ff) < sustain_min:
                        ff = sustain_min
                    cur = ff
                    pulse = ff
                    bt = 0
                else:
                    pulse = boost
                    cur = boost
        else:
            pulse = cur + out
            pulse = min(PULSE_MAX, max(-PULSE_MAX, pulse))
            cur = pulse

        u_out = 0 if abs(pulse) < DEADZONE else int(pulse)

        # --- 堵转保护 ---
        if abs(rps) < 0.05 and (stall_pwm_pct is None or abs(cur) > stall_pwm_pct):
            stall_cnt += 1
            if stall_cnt >= stall_ticks and stalled_at is None:
                stalled_at = i * T
                enabled = False     # 固件里 set_speed(0) 会把 enabled 清 0，之后永久不动
                bt = 0
                cur = 0.0
                u_out = 0
                pulse = 0
        else:
            stall_cnt = 0

        log.append((i * T, rps, cur, u_out))

    tail = log[-int(0.5 / T):]
    r = [x[1] for x in tail]
    peak = max(x[1] for x in log)
    print(f"  稳态 rps {min(r):.3f}~{max(r):.3f}  峰值 {peak:.3f}  "
          f"末态PWM {log[-1][2]:.1f}  " +
          (f"堵转保护@{stalled_at:.2f}s 停机" if stalled_at is not None else "未触发保护"))
    return log, stalled_at


print("模型: 静摩擦 15% / 动摩擦 4%，目标 0.2 r/s\n")

print("A 已烧入版本 (boost=11 固定1拍, 前馈1.67%, 堵转保护 1s 且无 PWM 条件)")
simulate(boost=11.0, mode='fixed', sustain_min=1.67, stall_ticks=20, stall_pwm_pct=None)

print("\nB 修正版本 (boost=15 转起来就退出, 前馈下限 5%, 堵转保护 40%/2s)")
simulate(boost=15.0, mode='moving', sustain_min=5.0, stall_ticks=40, stall_pwm_pct=40)

print("\nC 参考: boost=18 转起来就退出, 前馈下限 5%")
simulate(boost=18.0, mode='moving', sustain_min=5.0, stall_ticks=40, stall_pwm_pct=40)
