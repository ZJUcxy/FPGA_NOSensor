# -*- coding: utf-8 -*-
"""观测器闭环验证：PMSM + 25 kHz 电流环 + 定点 EEMF 观测器 + PLL

运行：python model/run_obs_sim.py
输出：控制台指标表 + model/results/*.png

模型假设（与 FPGA 现状一致）
---------------------------
* PWM/控制 25 kHz，Ts = 40 us；电流环 400 Hz 带宽（FPGA 内实现）；
* 电压指令下一周期生效（一拍延迟 + 零阶保持 -> 等效 1.5 Ts 执行超前）；
* 电流在谷点采样；观测器用「上一周期电压平均值 + 本周期末电流」，
  Park 角取周期中点 theta - w*Ts/2（sinc3 的 40 us 窗口 = 一个 PWM 周期）；
* 死区 2 us（=15 V/相）与 0.03 A RMS 电流噪声计入；观测器用指令电压，
  不做死区补偿——模拟真实系统里观测器看到的最大扰动；
* 转速环 5 kHz（每 5 个周期），PI = 2.5 / 120，输出限幅 ±25 A；
* 机械侧：风机平方转矩 + 粘滞摩擦 + 库仑摩擦。

注意：本模型是**算法/定点验证**模型，不含 PWM 纹波、磁饱和、温漂，
因此理想参数下的角度误差接近 0；真实误差主要来自参数失配、死区、
采样延时与噪声，见下表后几行。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from obs_ref import Ctrl, Motor, ObsFixed, ObsFloat, phase_of, to_q31, wrap_pi

TWOPI = 2.0 * math.pi


# --------------------------------------------------------------------------
# 电机 + 逆变器（含死区）
# --------------------------------------------------------------------------
class Plant:
    def __init__(self, m: Motor):
        self.m = m
        self.ia = 0.0
        self.ib = 0.0
        self.th = 0.0
        self.we = 0.0
        self.wm = 0.0

    def set_speed_rpm(self, rpm: float, theta0: float = 0.0):
        self.wm = rpm * TWOPI / 60.0
        self.we = self.wm * self.m.p
        self.th = theta0
        self.ia = self.ib = 0.0

    def rhs(self, ia, ib, th, we, wm, va, vb):
        m = self.m
        ea = -we * m.psif * math.sin(th)
        eb = we * m.psif * math.cos(th)
        dia = (va - m.Rs * ia - ea) / m.Ls
        dib = (vb - m.Rs * ib - eb) / m.Ls
        iq = -ia * math.sin(th) + ib * math.cos(th)
        te = 1.5 * m.p * m.psif * iq
        tl = m.k_load * wm * wm + m.B * wm + (m.T_c if abs(wm) > 1e-3 else 0.0)
        return dia, dib, we, (te - tl) / m.J

    def step(self, va: float, vb: float, dt: float, sub: int = 4):
        h = dt / sub
        for _ in range(sub):
            k1 = self.rhs(self.ia, self.ib, self.th, self.we, self.wm, va, vb)
            k2 = self.rhs(self.ia + .5 * h * k1[0], self.ib + .5 * h * k1[1],
                          self.th + .5 * h * k1[2], self.we, self.wm + .5 * h * k1[3], va, vb)
            k3 = self.rhs(self.ia + .5 * h * k2[0], self.ib + .5 * h * k2[1],
                          self.th + .5 * h * k2[2], self.we, self.wm + .5 * h * k2[3], va, vb)
            k4 = self.rhs(self.ia + h * k3[0], self.ib + h * k3[1],
                          self.th + h * k3[2], self.we, self.wm + h * k3[3], va, vb)
            self.ia += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            self.ib += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            self.th = wrap_pi(self.th + h / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]))
            self.wm += h / 6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3])
            self.we = self.wm * self.m.p


# --------------------------------------------------------------------------
# 仿真配置与主循环
# --------------------------------------------------------------------------
@dataclass
class SimCfg:
    profile: str = "const"        # const / ramp
    rpm0: float = 1500.0
    rpm1: float = 3000.0
    t_ramp: float = 1.5
    t_end: float = 0.8
    t_meas: float = 0.2
    init_err_deg: float = 0.0
    use_fixed: bool = True
    mismatch: tuple = (1.0, 1.0, 1.0)   # 真实 Rs/Ls/psif 相对模型值
    dead_time: float = 2.0e-6
    i_noise: float = 0.03               # A RMS
    delay_steps: int = 0                # 真实相对“中点角假设”的额外整拍延时
    dead_comp: bool = False             # 是否做死区前馈补偿
    record: bool = False
    seed: int = 1


@dataclass
class Result:
    rpm: float = 0.0
    err_rms: float = 0.0
    err_max: float = 0.0
    err_ss: float = 0.0
    emag: float = 0.0
    id: float = 0.0
    iq: float = 0.0
    traces: dict = field(default_factory=dict)
    vin: list = field(default_factory=list)
    iin: list = field(default_factory=list)


def run(cfg: SimCfg, obs=None) -> Result:
    m, c = Motor(), Ctrl()
    mp = Motor(Rs=m.Rs * cfg.mismatch[0], Ls=m.Ls * cfg.mismatch[1],
               psif=m.psif * cfg.mismatch[2])
    plant = Plant(mp)
    plant.set_speed_rpm(cfg.rpm0)
    obs = obs or (ObsFixed(m, c) if cfg.use_fixed else ObsFloat(m, c))
    obs.reset(math.radians(cfg.init_err_deg), plant.we / c.w_base)

    rng = np.random.default_rng(cfg.seed)
    Ts, ub = c.Ts, m.U_base
    n = int(round(cfg.t_end / Ts))
    kp_c = TWOPI * 400.0 * m.Ls
    ki_c = TWOPI * 400.0 * m.Rs
    ud_i = uq_i = 0.0
    spd_i = 0.0
    iq_ref = 0.0
    v_cmd = (0.0, 0.0)
    v_obs = (0.0, 0.0)        # 观测器看到的电压（指令值，无死区补偿）
    i_hist = [(0.0, 0.0)] * (cfg.delay_steps + 1)
    v_hist = [(0.0, 0.0)] * (cfg.delay_steps + 1)
    dead = cfg.dead_time / Ts * m.Vdc
    w_alpha = 1.0 - math.exp(-Ts / 3.0e-3)      # 3 ms 速度低通
    w_lpf = plant.we / c.w_base
    tr = {k: [] for k in ("t", "rpm", "rpm_ref", "err", "emag", "id", "iq")}

    for k in range(n):
        t = k * Ts
        if cfg.profile == "ramp":
            kk = min(1.0, t / cfg.t_ramp)
            rpm_ref = cfg.rpm0 + (cfg.rpm1 - cfg.rpm0) * kk
        else:
            rpm_ref = cfg.rpm0

        # 电流采样（含噪声）
        ia_m = plant.ia + rng.normal(0, cfg.i_noise)
        ib_m = plant.ib + rng.normal(0, cfg.i_noise)
        i_hist.append((ia_m, ib_m))
        v_hist.append(v_obs)
        # v 用“上一周期实际施加值”；i 可按 delay_steps 额外滞后，模拟采样延时估计错误
        i_use = i_hist[-(cfg.delay_steps + 1)]
        v_use = v_obs

        th_hat, w_hat, emag = obs.step(
            (v_use[0] / ub, v_use[1] / ub), (i_use[0] / c.I_base, i_use[1] / c.I_base))

        # 转速环 5 kHz（反馈用 3 ms 低通后的估计速度，模拟参考模型 w_f）
        if k % 5 == 0:
            err_w = rpm_ref * TWOPI / 60.0 - w_lpf * c.w_base / m.p
            raw = c.kp_w * err_w + spd_i
            iq_ref = max(-c.i_lim, min(c.i_lim, raw))
            if abs(raw) <= c.i_lim or (raw > 0 and err_w < 0) or (raw < 0 and err_w > 0):
                spd_i += c.ki_w * err_w * 5 * Ts
        w_lpf += w_alpha * (w_hat - w_lpf)

        # 电流环（dq 用带执行超前的角度）
        th_ctrl = wrap_pi(th_hat + w_hat * c.w_base * c.t_comp)
        sth, cth = math.sin(th_ctrl), math.cos(th_ctrl)
        id_m = cth * ia_m + sth * ib_m
        iq_m = -sth * ia_m + cth * ib_m
        wl = w_hat * c.w_base
        ud = kp_c * (0.0 - id_m) + ud_i - wl * m.Ls * iq_m
        uq = kp_c * (iq_ref - iq_m) + uq_i + wl * m.Ls * id_m + wl * m.psif
        ud_i += ki_c * (0.0 - id_m) * Ts
        uq_i += ki_c * (iq_ref - iq_m) * Ts
        mag = math.hypot(ud, uq)
        if mag > ub:
            ud, uq = ud * ub / mag, uq * ub / mag
        v_cmd = (cth * ud - sth * uq, sth * ud + cth * uq)
        # 死区前馈补偿（用测量电流判定方向）
        if cfg.dead_comp:
            icm = -ia_m - ib_m
            ca = dead * math.tanh(ia_m)
            cb = dead * math.tanh(ib_m)
            cc = dead * math.tanh(icm)
            v_cmd = (v_cmd[0] + 2.0 / 3.0 * (ca - 0.5 * cb - 0.5 * cc),
                     v_cmd[1] + (cb - cc) / math.sqrt(3.0))
        v_obs = v_cmd

        # 死区：实际电压 = 指令 - i/|i|*Vdead（1 A 过渡带，避免零流跳变）
        ic = -plant.ia - plant.ib
        dva = dead * math.tanh(plant.ia)
        dvb = dead * math.tanh(plant.ib)
        dvc = dead * math.tanh(ic)
        dv_alpha = 2.0 / 3.0 * (dva - 0.5 * dvb - 0.5 * dvc)
        dv_beta = (dvb - dvc) / math.sqrt(3.0)
        plant.step(v_cmd[0] - dv_alpha, v_cmd[1] - dv_beta, Ts, sub=4)

        if cfg.record:
            tr["t"].append(t)
            tr["rpm"].append(plant.wm * 60 / TWOPI)
            tr["rpm_ref"].append(rpm_ref)
            tr["err"].append(math.degrees(wrap_pi(th_hat - plant.th)))
            tr["emag"].append(emag * ub)
            tr["id"].append(id_m)
            tr["iq"].append(iq_m)

    i0 = max(1, int((cfg.t_end - cfg.t_meas) / Ts))
    if cfg.record:
        errs = np.array(tr["err"][i0:])
        res = Result(
            rpm=float(np.mean(tr["rpm"][i0:])),
            err_rms=float(np.sqrt(np.mean(errs ** 2))),
            err_max=float(np.max(np.abs(errs))),
            err_ss=float(np.mean(errs)),
            emag=float(np.mean(tr["emag"][i0:])),
            id=float(np.mean(np.abs(tr["id"][i0:]))),
            iq=float(np.mean(tr["iq"][i0:])),
            traces=tr, vin=v_hist, iin=i_hist,
        )
    else:
        res = Result()
    return res


# --------------------------------------------------------------------------
# 定点 vs 浮点：同一输入序列回放
# --------------------------------------------------------------------------
def replay_compare(vin, iin, c: Ctrl, m: Motor, theta0=0.0, w0=0.0):
    """把同一段 (v,i) 序列分别送浮点/定点观测器，比较状态差（量化代价）。

    只统计后一半（前一半是收敛暂态，两模型路径不同不代表精度）。
    """
    of, ox = ObsFloat(m, c), ObsFixed(m, c)
    of.reset(theta0, w0)
    ox.reset(theta0, w0)
    dth, dw, de = [], [], []
    n = len(vin) - 2
    for k in range(n):
        v = (vin[k][0] / m.U_base, vin[k][1] / m.U_base)
        i = (iin[k][0] / c.I_base, iin[k][1] / c.I_base)
        a, b, _ = of.step(v, i)
        x, y, _ = ox.step(v, i)
        if k * 2 < n:
            continue
        d = ((phase_of(x) - phase_of(a) + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)
        dth.append(abs(d))
        dw.append(abs(to_q31(b) - to_q31(y)))
        de.append(abs(to_q31(of.e_hat[0]) - ox.e_hat[0]))
    return max(dth), max(dw), max(de)


def main():
    out = Path(__file__).with_name("results")
    out.mkdir(exist_ok=True)
    c, m = Ctrl(), Motor()

    print("== 恒速稳态（空载，死区 2us + 0.03A 噪声） ==")
    print(f"{'rpm':>6} {'err_rms[deg]':>13} {'err_max[deg]':>13} {'|e|[V]':>9} "
          f"{'id[A]':>7} {'iq[A]':>7}")
    for rpm in (450, 900, 1500, 2000, 3000):
        r = run(SimCfg(rpm0=rpm, t_end=0.6, t_meas=0.2, record=True))
        print(f"{rpm:6d} {r.err_rms:13.2f} {r.err_max:13.2f} "
              f"{r.emag:9.1f} {r.id:7.2f} {r.iq:7.2f}")

    print("\n== 死区对低速的影响（同一转速，dead_time=0 / 2us） ==")
    for rpm in (450, 1500):
        r0 = run(SimCfg(rpm0=rpm, dead_time=0.0, record=True))
        r2 = run(SimCfg(rpm0=rpm, dead_time=2e-6, record=True))
        print(f"  {rpm:4d} rpm: 无死区 {r0.err_rms:5.2f} deg -> 2us 死区 {r2.err_rms:5.2f} deg")

    print("\n== 初始角误差 40 deg 收敛（1500 rpm） ==")
    r = run(SimCfg(rpm0=1500, init_err_deg=40, t_end=0.5, t_meas=0.2, record=True))
    print(f"  err_rms={r.err_rms:.2f} deg, err_ss={r.err_ss:.2f} deg")

    print("\n== 参数失配（1500 rpm, Rs x1.5 / Ls x0.7 / psi x1.1） ==")
    r = run(SimCfg(rpm0=1500, mismatch=(1.5, 0.7, 1.1), record=True))
    print(f"  err_rms={r.err_rms:.2f} deg, err_max={r.err_max:.2f} deg")

    print("\n== 单参数失配敏感性（1500 rpm） ==")
    print(f"{'case':<22} {'err_rms[deg]':>13} {'err_max[deg]':>13}")
    for name, mm in (("Rs +30%", (1.3, 1.0, 1.0)), ("Rs -30%", (0.7, 1.0, 1.0)),
                     ("Ls +30%", (1.0, 1.3, 1.0)), ("Ls -30%", (1.0, 0.7, 1.0)),
                     ("psi_f +15%", (1.0, 1.0, 1.15)), ("psi_f -15%", (1.0, 1.0, 0.85))):
        rr = run(SimCfg(rpm0=1500, mismatch=mm, record=True))
        print(f"{name:<22} {rr.err_rms:13.2f} {rr.err_max:13.2f}")

    print("\n== 延时多估一拍（电流比电压老 40 us，3000 rpm） ==")
    r = run(SimCfg(rpm0=3000, delay_steps=1, record=True))
    print(f"  err_rms={r.err_rms:.2f} deg, err_max={r.err_max:.2f} deg")

    print("\n== 升速 450 -> 2500 rpm / 1.5 s ==")
    r = run(SimCfg(profile="ramp", rpm0=450, rpm1=2500, t_ramp=1.5,
                   t_end=2.2, t_meas=0.5, record=True))
    print(f"  末端 {r.rpm:.1f} rpm, err_rms={r.err_rms:.2f} deg, "
          f"err_max={r.err_max:.2f} deg, iq={r.iq:.2f} A")

    print("\n== 定点 vs 浮点（同一 v/i 序列回放，统计后半段） ==")
    w0 = (450 * TWOPI / 60.0) * m.p / c.w_base
    dth, dw, de = replay_compare(r.vin, r.iin, c, m, theta0=0.0, w0=w0)
    print(f"  max|dtheta| = {dth} LSB (Q0.32) = {dth / 2**32 * 360:.2e} deg")
    print(f"  max|domega| = {dw} LSB (Q1.31) = {dw / 2**31:.2e} pu")
    print(f"  max|d(e_d)| = {de} LSB (Q1.31)")

    # ---- 图 ----
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False

        rc = run(SimCfg(rpm0=1500, init_err_deg=40, t_end=0.5, record=True))
        rr = run(SimCfg(profile="ramp", rpm0=900, rpm1=2500, t_ramp=1.2,
                        t_end=1.8, t_meas=0.4, record=True))

        fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        ax[0].plot(rc.traces["t"], rc.traces["rpm"], label="实际")
        ax[0].plot(rc.traces["t"], rc.traces["rpm_ref"], "--", label="给定")
        ax[0].set_ylabel("转速 [rpm]"); ax[0].legend(loc="best"); ax[0].grid(alpha=.3)
        ax[1].plot(rc.traces["t"], rc.traces["err"])
        ax[1].set_ylabel("角度误差 [deg]"); ax[1].grid(alpha=.3)
        ax[2].plot(rc.traces["t"], rc.traces["id"], label="id")
        ax[2].plot(rc.traces["t"], rc.traces["iq"], label="iq")
        ax[2].set_ylabel("电流 [A]"); ax[2].set_xlabel("t [s]")
        ax[2].legend(loc="best"); ax[2].grid(alpha=.3)
        fig.suptitle("1500 rpm / 初始角误差 40 deg 收敛（含死区与噪声）")
        fig.tight_layout(); fig.savefig(out / "converge_1500rpm.png", dpi=140)

        fig2, ax2 = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        ax2[0].plot(rr.traces["t"], rr.traces["rpm"], label="实际")
        ax2[0].plot(rr.traces["t"], rr.traces["rpm_ref"], "--", label="给定")
        ax2[0].set_ylabel("转速 [rpm]"); ax2[0].legend(loc="best"); ax2[0].grid(alpha=.3)
        ax2[1].plot(rr.traces["t"], rr.traces["err"])
        ax2[1].set_ylabel("角度误差 [deg]"); ax2[1].grid(alpha=.3)
        ax2[2].plot(rr.traces["t"], rr.traces["emag"])
        ax2[2].set_ylabel("|e| [V]"); ax2[2].set_xlabel("t [s]"); ax2[2].grid(alpha=.3)
        fig2.suptitle("升速 900 -> 2500 rpm (1.2 s)")
        fig2.tight_layout(); fig2.savefig(out / "ramp_900_2500rpm.png", dpi=140)
        print(f"\n图已保存: {out}")
    except Exception as exc:  # pragma: no cover
        print(f"[warn] 绘图失败: {exc}")


if __name__ == "__main__":
    main()
