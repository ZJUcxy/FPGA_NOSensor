# -*- coding: utf-8 -*-
"""无感观测器定点参考模型（Q1.31 标幺，25 kHz，与 RTL 逐位对应）

用途
----
1. **黄金模型**：Verilog 观测器按本文固定点语义实现时，逐步输出应与本模型一致
   （sin/cos 与 atan 的 CORDIC 迭代残差允许 1~2 LSB）。
2. **系数生成**：``python obs_ref.py --emit`` 输出 ``rtl/obs/obs_coeff.vh``。
3. **量化评估**：与同结构的浮点实现对比，给出 32 位定点的量化代价。

定点约定
--------
* 标幺基值
    I_b = 25 A（峰值）
    U_b = Vdc/sqrt(3) = 173.205 V（300 V 母线，SVPWM 线性区相电压峰值）
    w_b = 2*pi*600 rad/s（电角速度，Q31 量程 ±9000 rpm@p=4，兼顾分辨率与 PLL 增益）
* 电流、电压、反电势、角速度：Q1.31（int32，[-1, 1)）
* 电角度：Q0.32 相位累加器（uint32，2^32 = 360°，溢出即回绕）
* 角度误差 eps：Q1.31，**以 pi 归一化**（1.0 = 180°，与现有 cordic_sincos 的
  atan 表同标度：atan(1) = 0x2000_0000）
* 乘法：int32 x int32 -> int64，算术右移 31，饱和到 int32（同 fxp_pkg.vh）

观测器（估计 dq 系 EEMF，前向欧拉，Ts = 40 us）
------------------------------------------------
    d i_d/dt = (v_d - Rs*i_d + w*Ls*i_q - e_d)/Ls + L1*(i_d - i_d_hat)
    d i_q/dt = (v_q - Rs*i_q - w*Ls*i_d - e_q)/Ls + L1*(i_q - i_q_hat)
    d e_d/dt = L2*(i_d - i_d_hat)
    d e_q/dt = L2*(i_q - i_q_hat)
    L1 = 2*wo - Rs/Ls,  L2 = -Ls*wo^2,  wo = 2*pi*400 rad/s

鉴相：16 级 vectoring CORDIC 对 (e_q, -e_d) 求 atan2 得 eps，同时得 |e|：
    eps = atan2(-e_d, e_q) = theta_e - theta_hat
PLL：w_hat = Kp*eps + integ，integ += Ki*eps，theta_hat += w_hat*Ts
    Kp = 2*zeta*wn*pi/w_b，Ki = wn^2*Ts*pi/w_b  （wn = 2*pi*80 rad/s, zeta = 1）

相对原 5 kHz DSP 方案的差别（见 docs/01 §3）：
    * 采样率 25 kHz（Ts = 40 us），观测器带宽 250 Hz -> 400 Hz，PLL 30 Hz -> 80 Hz；
    * 鉴相由小角近似 -e_d/|e| 改为 atan2，大误差下线性度更好；
    * Park 角取周期中点 theta - w*Ts/2，与“上一周期电压平均值 + 本周期末电流”
      的时间基准一致（sinc3 的 40 us 窗口恰好等于一个 PWM 周期）。
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

TWO32 = 1 << 32
INT32_MAX = (1 << 31) - 1
INT32_MIN = -(1 << 31)
Q31 = 1 << 31  # 1.0


# --------------------------------------------------------------------------
# 定点基础运算
# --------------------------------------------------------------------------
def sat32(v: int) -> int:
    if v > INT32_MAX:
        return INT32_MAX
    if v < INT32_MIN:
        return INT32_MIN
    return int(v)


def mul_q31(a: int, b: int) -> int:
    """Q1.31 x Q1.31 -> Q1.31（64 位积，右移 31，饱和）。"""
    return sat32((int(a) * int(b)) >> 31)


def add_q31(a: int, b: int) -> int:
    """Q1.31 加（33 位中间和，饱和）。"""
    return sat32(int(a) + int(b))


def to_q31(x: float) -> int:
    return sat32(int(round(x * Q31)))


def from_q31(q: int) -> float:
    return int(q) / Q31


def phase_of(theta_rad: float) -> int:
    return int(round(theta_rad / (2.0 * math.pi) * TWO32)) & 0xFFFFFFFF


def rad_of(phase: int) -> float:
    return (int(phase) & 0xFFFFFFFF) / TWO32 * 2.0 * math.pi


def wrap_pi(x: float) -> float:
    return (x + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------------
# CORDIC（16 级）
# --------------------------------------------------------------------------
_K_CORDIC = 1.0
for _i in range(16):
    _K_CORDIC *= math.cos(math.atan(2.0 ** -_i))   # 1.6467602581

# pi 归一化 atan 表：atan(2^-i)/pi，Q1.31（与现有 cordic_sincos.v 同标度）
_ATAN_PI = [int(round(math.atan(2.0 ** -i) / math.pi * Q31)) for i in range(16)]


def cordic_vec16(x: int, y: int) -> tuple[int, int]:
    """vectoring：输入 (x, y) Q1.31，返回 (eps, mag)。

    eps = atan2(y, x)/pi（Q1.31，±1.0 = ±180°）；
    mag = sqrt(x^2+y^2)（Q1.31，旋转增益已折算，允许 >1.0）。
    x<0 时先把矢量旋转 180°（否则 vectoring 只在 ±90° 内收敛）。

    注：迭代中 x 会放大 Kc=1.6468 倍，RTL 需 34 bit 或预先右移 1 位，
    否则 |e| > 0.607 pu 时饱和（见 docs/02 §5.3）。
    """
    z = 0
    if x < 0:
        z = -Q31 if y < 0 else Q31     # 先记符号，再旋转 180°
        x, y = -x, -y
    for i in range(16):
        xs, ys = x >> i, y >> i
        if y < 0:
            x, y, z = x - ys, y + xs, z - _ATAN_PI[i]
        else:
            x, y, z = x + ys, y - xs, z + _ATAN_PI[i]
    return sat32(z), int(round(x * _K_CORDIC))


def cordic_sincos16(phase: int) -> tuple[int, int]:
    """rotation：Q0.32 相位 -> (sin, cos) Q1.31（与 cordic_sincos.v 数值等价）。"""
    ph = int(phase) & 0xFFFFFFFF
    if ph >= (1 << 31):
        ph -= 1 << 32          # 有符号 [-pi, pi)
    neg = 0
    if ph > (1 << 30):         # >  pi/2
        ph -= 1 << 31
        neg = 1
    elif ph < -(1 << 30):      # < -pi/2
        ph += 1 << 31
        neg = 1
    z = ph                      # pi 归一化 Q1.31
    x, y = int(_K_CORDIC * Q31), 0
    for i in range(16):
        xs, ys = x >> i, y >> i
        if z < 0:
            x, y, z = x + ys, y - xs, z + _ATAN_PI[i]
        else:
            x, y, z = x - ys, y + xs, z - _ATAN_PI[i]
    s, c = sat32(y), sat32(x)
    if neg:
        s, c = -s, -c
    return s, c


# --------------------------------------------------------------------------
# 参数
# --------------------------------------------------------------------------
@dataclass
class Motor:
    p: int = 4
    Rs: float = 0.18
    Ls: float = 1.0e-3
    psif: float = 0.105
    Vdc: float = 300.0
    J: float = 0.01
    B: float = 8.0e-4
    k_load: float = 1.42e-4
    T_c: float = 0.40

    @property
    def U_base(self) -> float:
        return self.Vdc / math.sqrt(3.0)

    @property
    def kt(self) -> float:
        return 1.5 * self.p * self.psif


@dataclass
class Ctrl:
    Ts: float = 40.0e-6
    I_base: float = 25.0
    w_base: float = 2.0 * math.pi * 600.0
    obs_wc: float = 2.0 * math.pi * 400.0
    pll_wn: float = 2.0 * math.pi * 80.0
    pll_zeta: float = 1.0
    e_pll_min: float = 0.06          # 标幺（≈10 V）
    w_max: float = 0.5               # 标幺（≈3000 rpm@p=4）
    kp_w: float = 2.5                # 转速环比例 [A/(rad/s)]
    ki_w: float = 120.0              # 转速环积分 [A/(rad/s)/s]
    i_lim: float = 25.0              # 转速环输出限幅 [A]
    t_comp: float = 1.5 * 40.0e-6    # 执行侧超前
    t_meas: float = 0.5 * 40.0e-6    # 测量侧滞后


@dataclass
class Coeff:
    a_v: int
    a_r: int
    a_w: int
    a_l1: int
    a_l2: int
    kp: int
    ki: int
    a_theta: int
    f_v: float = 0.0
    f_r: float = 0.0
    f_w: float = 0.0
    f_l1: float = 0.0
    f_l2: float = 0.0
    f_kp: float = 0.0
    f_ki: float = 0.0
    f_theta: float = 0.0
    L1: float = 0.0
    L2: float = 0.0

    @staticmethod
    def build(m: Motor, c: Ctrl) -> "Coeff":
        wo, wn = c.obs_wc, c.pll_wn
        L1 = 2.0 * wo - m.Rs / m.Ls
        L2 = -m.Ls * wo * wo
        f_v = c.Ts * m.U_base / (m.Ls * c.I_base)
        f_r = c.Ts * m.Rs / m.Ls
        f_w = c.Ts * c.w_base
        f_l1 = c.Ts * L1
        f_l2 = c.Ts * L2 * c.I_base / m.U_base
        f_kp = 2.0 * c.pll_zeta * wn * math.pi / c.w_base
        f_ki = wn * wn * c.Ts * math.pi / c.w_base
        f_theta = c.Ts * c.w_base / math.pi
        return Coeff(
            a_v=to_q31(f_v), a_r=to_q31(f_r), a_w=to_q31(f_w),
            a_l1=to_q31(f_l1), a_l2=to_q31(f_l2),
            kp=to_q31(f_kp), ki=to_q31(f_ki), a_theta=to_q31(f_theta),
            f_v=f_v, f_r=f_r, f_w=f_w, f_l1=f_l1, f_l2=f_l2,
            f_kp=f_kp, f_ki=f_ki, f_theta=f_theta, L1=L1, L2=L2,
        )

    def as_dict(self) -> dict[str, int]:
        return {k: getattr(self, k) for k in
                ("a_v", "a_r", "a_w", "a_l1", "a_l2", "kp", "ki", "a_theta")}


# --------------------------------------------------------------------------
# 观测器
# --------------------------------------------------------------------------
class ObsBase:
    def __init__(self, m: Motor, c: Ctrl):
        self.m, self.c = m, c
        self.k = Coeff.build(m, c)

    def reset(self, theta_rad: float = 0.0, w_pu: float = 0.0):
        raise NotImplementedError

    def step(self, v_pu, i_pu):
        raise NotImplementedError


class ObsFloat(ObsBase):
    """浮点参考实现（与定点结构完全一致，只差舍入）。"""

    def __init__(self, m: Motor, c: Ctrl):
        super().__init__(m, c)
        self.reset()

    def reset(self, theta_rad=0.0, w_pu=0.0):
        self.theta, self.w, self.integ = theta_rad, w_pu, w_pu
        self.i_hat = [0.0, 0.0]
        self.e_hat = [0.0, 0.0]
        self.emag = 0.0

    def step(self, v_pu, i_pu):
        k, c = self.k, self.c
        th = self.theta - 0.5 * self.w * k.f_theta * math.pi
        cth, sth = math.cos(th), math.sin(th)
        idm = cth * i_pu[0] + sth * i_pu[1]
        iqm = -sth * i_pu[0] + cth * i_pu[1]
        vd = cth * v_pu[0] + sth * v_pu[1]
        vq = -sth * v_pu[0] + cth * v_pu[1]
        idh, iqh = self.i_hat
        edh, eqh = self.e_hat
        ed_i, eq_i = idm - idh, iqm - iqh
        did = (k.f_v * vd - k.f_r * idh + k.f_w * self.w * iqh
               - k.f_v * edh + k.f_l1 * ed_i)
        diq = (k.f_v * vq - k.f_r * iqh - k.f_w * self.w * idh
               - k.f_v * eqh + k.f_l1 * eq_i)
        self.i_hat = [idh + did, iqh + diq]
        self.e_hat = [edh + k.f_l2 * ed_i, eqh + k.f_l2 * eq_i]
        emag = math.hypot(*self.e_hat)
        self.emag = emag
        if emag > c.e_pll_min:
            eps = math.atan2(-self.e_hat[0], self.e_hat[1]) / math.pi
        else:
            eps = 0.0
            self.integ *= 0.999
        self.integ += k.f_ki * eps
        self.integ = max(-c.w_max, min(c.w_max, self.integ))
        self.w = max(-c.w_max, min(c.w_max, k.f_kp * eps + self.integ))
        self.theta = wrap_pi(self.theta + self.w * k.f_theta * math.pi)
        return self.theta, self.w, emag


class ObsFixed(ObsBase):
    """与 RTL 逐位对应的定点实现。"""

    def __init__(self, m: Motor, c: Ctrl):
        super().__init__(m, c)
        self.reset()

    def reset(self, theta_rad=0.0, w_pu=0.0):
        self.theta = phase_of(theta_rad)
        self.w = to_q31(w_pu)
        self.integ = self.w
        self.i_hat = [0, 0]
        self.e_hat = [0, 0]
        self.emag = 0

    def step(self, v_pu, i_pu):
        k, c = self.k, self.c
        v_pu = [to_q31(x) for x in v_pu]      # 允许传浮点标幺值
        i_pu = [to_q31(x) for x in i_pu]
        # 中点角：theta - w*Ts/2（a_theta 为每拍相位增量）
        half = mul_q31(k.a_theta, self.w) >> 1
        th = (self.theta - half) & 0xFFFFFFFF
        sth, cth = cordic_sincos16(th)

        def park(a, b):
            return (add_q31(mul_q31(a, cth), mul_q31(b, sth)),
                    add_q31(mul_q31(b, cth), -mul_q31(a, sth)))

        idm, iqm = park(i_pu[0], i_pu[1])
        vd, vq = park(v_pu[0], v_pu[1])
        idh, iqh = self.i_hat
        edh, eqh = self.e_hat
        ed_i = add_q31(idm, -idh)
        eq_i = add_q31(iqm, -iqh)
        w_i = mul_q31(k.a_w, self.w)

        did = mul_q31(k.a_v, vd)
        did = add_q31(did, -mul_q31(k.a_r, idh))
        did = add_q31(did, mul_q31(w_i, iqh))
        did = add_q31(did, -mul_q31(k.a_v, edh))
        did = add_q31(did, mul_q31(k.a_l1, ed_i))

        diq = mul_q31(k.a_v, vq)
        diq = add_q31(diq, -mul_q31(k.a_r, iqh))
        diq = add_q31(diq, -mul_q31(w_i, idh))
        diq = add_q31(diq, -mul_q31(k.a_v, eqh))
        diq = add_q31(diq, mul_q31(k.a_l1, eq_i))

        self.i_hat = [add_q31(idh, did), add_q31(iqh, diq)]
        self.e_hat = [add_q31(edh, mul_q31(k.a_l2, ed_i)),
                      add_q31(eqh, mul_q31(k.a_l2, eq_i))]

        eps, mag = cordic_vec16(self.e_hat[1], -self.e_hat[0])
        self.emag = mag
        if mag < to_q31(c.e_pll_min):
            eps = 0
            self.integ = sat32(int(self.integ * 0.999))
        self.integ = add_q31(self.integ, mul_q31(k.ki, eps))
        self.integ = max(-to_q31(c.w_max), min(to_q31(c.w_max), self.integ))
        self.w = add_q31(mul_q31(k.kp, eps), self.integ)
        self.theta = (self.theta + mul_q31(k.a_theta, self.w)) & 0xFFFFFFFF
        return rad_of(self.theta), from_q31(self.w), from_q31(mag)


# --------------------------------------------------------------------------
# 系数头文件
# --------------------------------------------------------------------------
_HEADER = """// -----------------------------------------------------------------------------
// obs_coeff.vh : 无感观测器定点系数（自动生成，勿手改）
// 生成脚本: python model/obs_ref.py --emit
// 生成参数: Rs={Rs} ohm, Ls={Ls} mH, psi_f={psif} Wb, Vdc={Vdc} V, p={p}
//           I_b={Ib} A, U_b={Ub:.6f} V, w_b=2*pi*{wb:.0f} rad/s
//           Ts={Ts_us} us (25 kHz), wo=2*pi*{wo:.0f} rad/s, wn=2*pi*{wn:.0f} rad/s
// 约定: 所有量为 Q1.31 标幺; 角度为 Q0.32 相位; 乘法用 >>>31 后饱和
// -----------------------------------------------------------------------------
`ifndef OBS_COEFF_VH
`define OBS_COEFF_VH

// v -> di: Ts*U_b/(Ls*I_b)          = {fv:.9f}
localparam signed [31:0] OBS_A_V     = 32'sd{av};
// i -> di: Ts*Rs/Ls                 = {fr:.9f}
localparam signed [31:0] OBS_A_R     = 32'sd{ar};
// w -> 交叉耦合: Ts*w_b             = {fw:.9f}
localparam signed [31:0] OBS_A_W     = 32'sd{fw_q};
// 电流误差反馈: Ts*L1               = {fl1:.9f}
localparam signed [31:0] OBS_A_L1    = 32'sd{al1};
// 电流误差 -> e: Ts*L2*I_b/U_b      = {fl2:.9f}
localparam signed [31:0] OBS_A_L2    = {l2_lit};
// PLL 比例: 2*zeta*wn*pi/w_b        = {fkp:.9f}
localparam signed [31:0] OBS_KP      = 32'sd{kp};
// PLL 积分步长: wn^2*Ts*pi/w_b      = {fki:.9f}
localparam signed [31:0] OBS_KI      = 32'sd{ki};
// w -> 角度增量: Ts*w_b/pi（Q0.32 相位 LSB / 标幺 w / 拍）
localparam signed [31:0] OBS_A_THETA = 32'sd{ath};
// PLL 起作用的 e 门限（标幺，10 V）
localparam signed [31:0] OBS_E_MIN   = 32'sd{emin};
// 角速度限幅（标幺，0.5 = 3000 rpm @p=4）
localparam signed [31:0] OBS_W_MAX   = 32'sd{wmax};
// 执行侧角度超前（Q0.32 相位 LSB，按标幺 w 计）
localparam signed [31:0] OBS_LEAD    = 32'sd{lead};
// 测量侧角度滞后（Q0.32 相位 LSB，按标幺 w 计）
localparam signed [31:0] OBS_LAG     = 32'sd{lag};

`endif // OBS_COEFF_VH
"""


def emit_header(m: Motor, c: Ctrl, out: Path) -> None:
    k = Coeff.build(m, c)
    txt = _HEADER.format(
        Rs=m.Rs, Ls=m.Ls * 1e3, psif=m.psif, Vdc=m.Vdc, p=m.p,
        Ib=c.I_base, Ub=m.U_base, wb=c.w_base / (2 * math.pi),
        Ts_us=c.Ts * 1e6, wo=c.obs_wc / (2 * math.pi), wn=c.pll_wn / (2 * math.pi),
        fv=k.f_v, fr=k.f_r, fw=k.f_w, fl1=k.f_l1, fl2=k.f_l2,
        fkp=k.f_kp, fki=k.f_ki, fw_q=k.a_w,
        av=k.a_v, ar=k.a_r, al1=k.a_l1, al2=k.a_l2, kp=k.kp, ki=k.ki,
        l2_lit=(f"-32'sd{-k.a_l2}" if k.a_l2 < 0 else f"32'sd{k.a_l2}"),
        ath=k.a_theta,
        emin=to_q31(c.e_pll_min),
        wmax=to_q31(c.w_max),
        lead=to_q31(c.t_comp / c.Ts * k.f_theta),
        lag=to_q31(c.t_meas / c.Ts * k.f_theta),
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(txt, encoding="utf-8")
    print(f"[emit] {out}  ({len(txt)} bytes)")
    for name, val in k.as_dict().items():
        print(f"  {name:8s} = {val:>12d}   ({from_q31(val):.9f})")


def main() -> None:
    ap = argparse.ArgumentParser(description="无感观测器定点系数/自检")
    ap.add_argument("--emit", action="store_true", help="生成 rtl/obs/obs_coeff.vh")
    ap.add_argument("--out", default="rtl/obs/obs_coeff.vh")
    ap.add_argument("--wo", type=float, default=400.0, help="观测器带宽 [Hz]")
    ap.add_argument("--wn", type=float, default=80.0, help="PLL 自然频率 [Hz]")
    args = ap.parse_args()

    m, c = Motor(), Ctrl()
    c.obs_wc = 2 * math.pi * args.wo
    c.pll_wn = 2 * math.pi * args.wn
    if args.emit:
        emit_header(m, c, Path(args.out))
    else:
        k = Coeff.build(m, c)
        print(f"U_b = {m.U_base:.6f} V, w_b = {c.w_base:.3f} rad/s")
        print(f"L1 = {k.L1:.3f}, L2 = {k.L2:.3f}")
        for name, val in k.as_dict().items():
            print(f"  {name:8s} = {val:>12d}   ({from_q31(val):.9f})")


if __name__ == "__main__":
    main()
