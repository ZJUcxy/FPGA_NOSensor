# 无感观测器 FPGA 实现方案（Kintex-7 / 100 MHz / 25 kHz）

> 目标器件：`xc7k325tffg900-2`（Vivado 2022.2）
> 前提：FOC 电流环、SVPWM、保护、I/f 起动已在 RTL 中实现（基线见 `README §4`）
> 本文回答四个问题：**放在哪、怎么算、占多少、怎么验**

---

## 1. 总体架构

### 1.1 数据流

```
                   ┌──────────────────────────── motor_ctrl_core (100 MHz) ────────────────────────────┐
  AMC1306 ×3 ──► amc1306_if ──► ia/ib/ic ──► clarke ──► iαβ ─┐                                  │
   (19.2 MHz)     (sinc3)                                    │                                  │
                                                             ▼                                  │
  SVPWM 占空比 ──► uαβ 迟一拍寄存器 ─────────────────────► obs_top ──► θ̂ / θ_ctrl / ω̂ / |ê| ──┐  │
                                                             ▲                                │  │
                                              θ̂(k−1), ω̂(k−1)│                                │  │
                                                             │                                ▼  │
  AXI 参数 ──► axi_regs ──► 系数/使能/门限 ───────────────────┘                    cmd_mux / theta_interp
                                                                                          │
  编码器(可选) ────────────────────────────────────────────────────────────────────────────┘
                                                                                          ▼
                                                                         Park → PI → 限幅 → SVPWM
```

### 1.2 设计原则

| 原则 | 做法 |
|---|---|
| **单时钟域** | 观测器全部跑在 100 MHz（`clk_100m`），与 FOC 同域；只有 AMC 的 19.2 MHz 侧保留既有同步器 |
| **同拍对齐** | `pwm_tick`（谷点）为唯一节拍：采样、观测、控制、SVPWM 装载都在同一拍序里排定（§5） |
| **定常系数** | 观测器是线性定常系统，系数由脚本生成成 `localparam`，RTL 里不做除法、不做开方（向量 CORDIC 替代） |
| **可回退** | 保留 AXI 软件角度通路与快照通路，观测器输出与软件模型可在线 A/B 对比（§2.3） |
| **零改动接入** | `if_startup` 的判据输入从"软件角/软件角速度"换成"θ̂/ω̂ 每拍增量"，状态机逻辑不动（§2.2） |

### 1.3 新增模块一览

| 模块 | 功能 | 估算规模 |
|---|---|---|
| `obs_top.v` | 顶层：节拍编排、捕获、输出 | 控制逻辑 ~300 LUT |
| `obs_park4.v` | iαβ/uαβ → idq/vdq（8 次 Q31 乘） | 2 个共享乘法器 |
| `obs_core.v` | 8 状态 EEMF 观测器更新（约 14 次乘） | 同上 |
| `obs_cordic_vec.v` | 16 级 vectoring CORDIC：ε 与 \|ê\| | ~2.5k LUT |
| `obs_pll.v` | PLL：Kp/Ki、积分限幅、角度累加 | ~4 次乘 + 2 个 33 位加 |
| `obs_angle.v` | 中点角/超前角计算（θ̂ ∓ ω̂·Ts/2、+1.5Ts） | 2 次乘 + 回绕 |
| `obs_sel.v` | 观测/软件角度选择，模式切换与预置 | 少量逻辑 |
| `obs_snap.v` | 观测器状态快照（AXI 回读 / 调试） | 1 组寄存器 |

---

## 2. 与现有 FOC 的集成

### 2.1 接入点（现有 `motor_ctrl_core` 的信号名）

| 现有信号 | 现在来源 | 改为 |
|---|---|---|
| `theta_use`（`obs_port` 输出） | 软件 `THETA_IN` 提交值 | `obs_top.theta_ctrl`（含 1.5Ts 超前） |
| `omega_cmd`（`obs_port` 输出） | 软件 `SPEED_IN`×`SPEED_K` | `obs_top.omega_step`（每拍 Q0.32 增量） |
| `theta_now`（`theta_interp` 输出） | 软件角 + 外推 | `obs_top.theta_hat`（不含超前） |
| `if_startup` 的 `theta_now_i / omega_step_i` | 同上 | 同上（切换判据用**无超前**的 θ̂） |
| `obs_en`（0x0B0 bit0） | 软件使能 | 保持，另加 `obs_use_angle`（0x130 bit0）选择是否用 RTL 角度 |

`theta_interp` 保留：`accept_i = 1`、`n_i = 0`、`angle_lead_i = 0`，它退化为一级寄存/对齐，
把 `theta_ctrl` 送到 `theta_park`；`omega_step_o` 仍驱动 `protect` 的失速判据与 AXI。

### 2.2 I/f 判据的无缝替换

`if_startup` 内部逻辑（现有）：

```
判据： |ω̂| ≥ w_switch   且   |wrap(θ_f − θ̂)| ≤ theta_win   且   连续 switch_n 拍
```

只需把 `theta_now_i`/`omega_step_i` 换成观测器输出，`switch_n` 由 10 改为 50（2 ms），
`blend_n` 由 200 改为 2500（100 ms）。**状态机、淡入算法、故障处理全部复用。**

### 2.3 双通路 A/B（调试期必做）

```
                ┌── 软件模型（MicroBlaze）──► THETA_IN/SPEED_IN ──┐
  iαβ/uαβ 快照 ─┤                                                ├─► obs_sel ─► FOC
                └── RTL 观测器 ──────────────────────────────────┘
```

- 快照通路（`obs_port` + 0x100~0x124）保持原样，软件模型继续每 5 kHz 提交角度；
- 新增 `obs_snap`：0x14C~0x168 回读 θ̂、ω̂、êd、êq、ε、|ê|、îd、îq；
- 用同一段快照对比两个实现的角度差，**连续 1 小时 <2° 后**再把 `obs_use_angle` 置 1。

### 2.4 模式与安全

- `obs_use_angle = 0`：行为与现在完全一致（软件角），可用于回退；
- `obs_use_angle = 1` 且 `state == SENS`：使用 θ̂；
- 观测器自身故障（`|ê|` 长期低于门限但 ω̂ 非零、或 ω̂ 超限）→ 置 `fault_mask` 对应位，
  由 `protect` 统一处理（不新增封波通路）。

---

## 3. 定点格式与标幺

### 3.1 基值与量纲

| 量 | 基值 | 格式 | 量程/分辨率 |
|---|---|---|---|
| 电流 | `I_b = 25 A` | Q1.31 | ±25 A / 1.2e-8 A |
| 电压 | `U_b = Vdc/√3 = 173.2 V` | Q1.31 | ±173 V / 8e-8 V |
| 反电动势 | 同电压 | Q1.31 | ±173 V |
| 电角速度 | `ω_b = 2π·600 = 3770 rad/s` | Q1.31 | ±1885 rad/s（±9000 rpm@p=4）/ 1.8e-6 rad/s |
| 电角度 | 2π | Q0.32（uint32） | 360° / 1.5e-9 rad（自然回绕） |
| 角度误差 ε | **π** | Q1.31 | ±180° |

> 与现有 RTL 的一致性：`ualpha/ubeta` 已经是"1.0 = Vdc/√3"的标幺（`svpwm.to_cmp` 中
> `cmp = 2000·(0.5 + u/√3)`），电流标幺与 `amc1306_if` 的 `scale` 寄存器一致；
> 观测器直接吃这两路，不需要额外定标。

### 3.2 系数（脚本生成）

```bash
python model/obs_ref.py --emit        # 生成 rtl/obs/obs_coeff.vh
```

```verilog
localparam signed [31:0] OBS_A_V     = 32'sd595128126;   // 0.277128  Ts*U_b/(Ls*I_b)
localparam signed [31:0] OBS_A_R     = 32'sd15461882;    // 0.007200  Ts*Rs/Ls
localparam signed [31:0] OBS_A_W     = 32'sd323832905;   // 0.150796  Ts*w_b
localparam signed [31:0] OBS_A_L1    = 32'sd416315324;   // 0.193862  Ts*L1
localparam signed [31:0] OBS_A_L2    = -32'sd78315722;   // -0.036469 Ts*L2*I_b/U_b
localparam signed [31:0] OBS_KP      = 32'sd1799071694;  // 0.837758  2*zeta*wn*pi/w_b
localparam signed [31:0] OBS_KI      = 32'sd18086241;    // 0.008422  wn^2*Ts*pi/w_b
localparam signed [31:0] OBS_A_THETA = 32'sd103079215;   // 0.048000  Ts*w_b/pi
localparam signed [31:0] OBS_E_MIN   = 32'sd128849019;   // 0.06      10 V 门限（标幺）
localparam signed [31:0] OBS_W_MAX   = 32'sd1073741824;  // 0.5       3000 rpm
```

### 3.3 运算约定

```verilog
// Q31 乘：64 位积，算术右移 31，饱和（与 fxp_pkg.vh 一致）
wire signed [63:0] p = a * b;
wire signed [31:0] r = sat_s64(p >>> 31);

// Q31 加：33 位中间和，饱和
wire signed [31:0] s = sat_add32(a, b);

// 角度：Q0.32 自然溢出回绕，不做饱和
theta_q32 <= theta_q32 + d_theta;     // 2^32 自动 mod
```

**不要**对角度做饱和：饱和会让角度卡死，PLL 失去跟踪；回绕才是"模 2π"的语义。

---

## 4. 模块设计

### 4.1 `obs_park4`：iαβ/uαβ → dq

```
id =  iα·cosθ + iβ·sinθ        vd =  vα·cosθ + vβ·sinθ
iq =  iβ·cosθ − iα·sinθ        vq =  vβ·cosθ − vα·sinθ
```

- 8 次 Q31 乘，2 个乘法器复用 → 4 拍；
- `sinθ/cosθ` 来自 `cordic_sincos`（复用现有模块，17 拍延迟）；
- 输入 `θ_park = θ̂ − ω̂·Ts/2`（中点角，§5）。

### 4.2 `obs_core`：观测器更新

```
ed_i = id − îd;  eq_i = iq − îq
w_i  = a_w·ω̂
dîd  = a_v·vd − a_r·îd + w_i·îq − a_v·êd + a_l1·ed_i
dîq  = a_v·vq − a_r·îq − w_i·îd − a_v·êq + a_l1·eq_i
îd += dîd;  îq += dîq
êd += a_l2·ed_i;  êq += a_l2·eq_i
```

- 14 次乘 + 12 次加，2 乘法器 → 7 拍；关键路径是"乘 → 加 → 饱和 → 乘"，
  乘法结果**必须打拍**再进加法树（否则 100 MHz 下组合路径 ~15 ns）；
- 状态寄存器：`i_hat_d/q`、`e_hat_d/q`（各 32 位）；
- 溢出保护：`sat_add32` 在每级加法后使用；`ê` 物理上不会超过 1.0，但迭代初期需要饱和保护。

### 4.3 `obs_cordic_vec`：鉴相与幅值

```
输入 (x, y) = (êq, −êd)                    // 目标：atan2(y, x) = Δθ
前置：if (x < 0) { x,y = −x,−y; z = ±π }   // 否则 |Δθ|>90° 不收敛
16 级：if (y < 0) { x,y,z = x−y·2⁻ⁱ, y+x·2⁻ⁱ, z−atanᵢ }
       else      { x,y,z = x+y·2⁻ⁱ, y−x·2⁻ⁱ, z+atanᵢ }
输出：ε = z（π 归一化 Q1.31）；|ê| = x_final · 0.6072529
```

要点：

| 项 | 处理 | 原因 |
|---|---|---|
| **位宽** | x、y 用 **34 位**（或输入右移 1 位） | 迭代中矢量幅值放大 `Kc = 1.6468`，`|ê|>0.607 pu` 时 32 位会饱和 |
| atan 表 | `atan(2⁻ⁱ)/π`，Q1.31 | 与现有 `cordic_sincos.v` 同一张表，`atan(1)=0x2000_0000` |
| 幅值 | 末级 x 乘 0.6072529 | 环形/线性增益补偿 |
| 门限比较 | `|ê|` 与 `OBS_E_MIN` 比较 | 省掉乘法，直接比较 x 终值与 `0.06/0.6073` |

> 现有 `cordic_sincos` 是旋转模式（相位→sin/cos），本模块是**矢量模式**（坐标→角度+模），
> 两者 atan 表相同、结构相似，可写成同一份参数化代码的两种 `MODE`。

### 4.4 `obs_pll`：环路

```
if (|ê| < e_min) begin  ε = 0; integ <= integ − (integ >>> 10); end   // ×0.999 衰减
else                    integ <= sat(integ + ki·ε)

w_pu  <= sat(kp·ε + integ)            // 限幅 ±OBS_W_MAX
theta <= theta + a_theta·w_pu         // Q0.32 回绕
```

- `integ` 用 33 位中间和再饱和，防止大误差时溢出；
- 切换瞬间**预置**：`switch_req` 有效时 `theta <= θ_f`、`integ <= ω_f/ω_b`，避免切换后重新收敛；
- `w_pu` 限幅 ±0.5（Q31），同时防止 `a_theta·w` 溢出。

### 4.5 `obs_angle`：两个角度

```
θ̂         → 交付切换判据、AXI 回读（"当前转子角"）
θ_park    = θ̂ − ω̂·0.5Ts   → 观测器自己的 Park（中点角）
θ_ctrl    = θ̂ + ω̂·1.5Ts   → 控制通路 Park（执行超前）
```

三者的相位增量都用 `mul_q31(OBS_A_THETA, w_pu)` 后按 1/2、3/2 缩放，避免引入第二套定标。

### 4.6 `obs_sel`：模式选择

```
theta_out = (obs_use_angle && state==SENS) ? θ_ctrl : θ_commit
omega_out = (obs_use_angle && state==SENS) ? ω_step : ω_commit
```

切换在 `pwm_tick` 上做，保证相位连续；切换瞬间把 `θ_ctrl − θ_commit` 的差值记入
`blend` 寄存器（可选），用于分析切换冲击。

---

## 5. 时序预算（一个 PWM 周期 = 4000 clk）

### 5.1 拍序（从 `pwm_tick` 起）

| 拍 | 动作 | 模块 | 备注 |
|---|---|---|---|
| 0 | 锁存 iαβ、uαβ（迟一拍）、θ̂、ω̂ | `obs_top` | 与现有 `i_alpha_r <= ialpha_c` 同拍 |
| 1–18 | `sin/cos(θ_park)` | `cordic_sincos` | 17 拍（16 级 + 输出级） |
| 19–24 | Park（8 乘 / 2 路） | `obs_park4` | |
| 25–40 | 观测器更新（14 乘 / 2 路 + 加） | `obs_core` | 乘后打拍 |
| 41–60 | vectoring CORDIC（16 级 + 前置） | `obs_cordic_vec` | 34 位加减 |
| 61–66 | PLL（2 乘 + 积分 + 角度累加） | `obs_pll` | |
| 67–70 | θ_park/θ_ctrl 计算 | `obs_angle` | |
| ~75 | 观测器完成，`obs_valid` 拉高 | | 占周期 1.9 % |
| 75–92 | `sin/cos(θ_ctrl)`（控制通路） | `cordic_sincos` | 比现状晚 ~75 拍 |
| 93–110 | Park + PI | | |
| 111–210 | 矢量限幅（开方+除法，约 96 拍） | `vlim` | 既有 |
| 4000 | 下一谷点，装载 SVPWM | | 余量 >90 % |

> 现有控制通路在谷点后约 300 拍才启动 `vlim`（`calc_cnt >= 300` 的等待），因此把观测器
> 插在 CORDIC 之前**不会增加关键路径**；若追求更短延迟，可并行实例化第二个
> `cordic_sincos`（+1.5k LUT），把控制通路起点提前到 0 拍。

### 5.2 建立/保持与流水

- 所有乘法器输出加一级寄存器（`(* use_dsp = "yes" *)` 或推断）；
- 32×32 乘在 Kintex-7 上是 3 个 DSP48E1 级联（25×18 拆分），内部已带流水，综合时
  设置 `-directive PerformanceOptimized` 即可满足 100 MHz（10 ns 非常宽松）；
- 唯一需要关注的长路径是 `obs_core` 的"乘 → 加 → 饱和"链，按 §5.1 分成 25–40 拍。

---

## 6. 定点实现细节与陷阱

### 6.1 符号（最容易错的地方）

| 量 | 正确符号 | 写反的后果 |
|---|---|---|
| `L2` | **负**（`−Ls·ωo²`） | 观测器发散 |
| `ε = atan2(−êd, êq)` | 负号在 `êd` | PLL 反向锁定（θ̂ = −θe） |
| `ed = −E·sin(Δθ)` | 负号 | 同上 |
| `θ_park = θ̂ − ω̂Ts/2` | 减 | 3000 rpm 固定偏差 1.4° |
| `θ_ctrl = θ̂ + ω̂·1.5Ts` | 加 | id 浪费、转矩下降 |

### 6.2 CORDIC 幅值溢出

vectoring 迭代中 `x` 每级乘以 `sec(atan(2⁻ⁱ))`，累计 `1/0.6073 = 1.6468`。
若 `x/y` 只用 32 位，`|ê| > 0.607 pu`（≈105 V）时 `x` 溢出饱和，`|ê|` 卡在 173 V，
PLL 门限判断失效（本模型第一版就踩了这个坑）。**必须 34 位或输入右移 1 位。**

### 6.3 PLL 门限与不可观测区

`|ê| < 10 V` 时 `ε` 无意义（噪声主导）。处理：`ε = 0`、积分器缓慢衰减（`integ − integ/1024`），
角度按当前 ω̂ 自由滑行。这样在定位/I/f 期间观测器"跟着转但不乱跑"，切换时能立即接管。

### 6.4 积分抗饱和

`integ` 限幅 ±0.5（对应 ±1885 rad/s）。饱和时停止同向积分（条件积分），避免切换后长时间
退饱和造成角度超调。

### 6.5 角度回绕

`θ_q32` 用 32 位无符号加法自然回绕；`wrap(θ_f − θ̂)` 用有符号差再取模：
`d = θ_f − θ̂`（32 位有符号）即天然落在 `[−π, π)`，不需要额外判断。

### 6.6 复位与初值

| 场景 | 处理 |
|---|---|
| 上电/软复位 | `î=ê=0`、`integ=0`、`θ̂=0`；`obs_valid=0` |
| 进入 ALIGN | 观测器继续运行（自由滑行），不参与控制 |
| 切换请求 | `θ̂ ← θ_f`、`integ ← ω_f/ω_b`、`obs_valid ← 1` |
| 故障封波 | 观测器保持运行（便于故障录波），`obs_use_angle` 清零 |

---

## 7. 资源与性能预算

### 7.1 逻辑资源（估算，综合后回填）

| 模块 | DSP48E1 | LUT | FF | 说明 |
|---|---|---|---|---|
| `obs_park4` + `obs_core`（共享 2 乘法器） | 6 | 800 | 400 | 32×32 按 3 DSP 拆分 |
| `obs_cordic_vec` | 0 | 2500 | 900 | 34 位三级加减 × 16 |
| `cordic_sincos`（复用 1 个 + 新增 1 个） | 0 | 3000 | 1200 | 现有模块 |
| `obs_pll` + `obs_angle` | 4 | 500 | 300 | |
| `obs_sel` / `obs_snap` / `obs_top` | 0 | 700 | 500 | |
| **合计（新增）** | **≈10** | **≈7.5k** | **≈3.3k** | 占 325T 的 LUT 3.7 %、DSP 1.2 % |

Kintex-7 325T：203 800 LUT、840 DSP48E1、445 BRAM36、407 600 FF。
既有 FOC 约 15~25k LUT、60~80 DSP，新增观测器后仍有大量余量，**不需要优化资源**。

### 7.2 时序

- 目标 100 MHz（10 ns），单周期最差路径为 32×32 乘 + 33 位饱和加，约 8~9 ns；
- 若综合报 WNS < 0，把乘法结果与加法树之间插入一级寄存器（§5.1 已预留拍）；
- 无跨时钟域新增（观测器全在 100 MHz 域）。

### 7.3 死区补偿（与观测器配套，建议同批实现）

观测器精度受死区主导（`docs/01 §8.2`），建议在 SVPWM 前加一级前馈：

```
每相：u_comp = u_cmd + Vdead·f(i)      f(i) = tanh(i/I_lin) 或 分段线性
Vdead = Td/Ts·Vdc                       Td = 2 µs, Ts = 40 µs → 15 V
```

- `I_lin` 取 10~20 % 额定电流，过零区线性化，避免 `sign()` 跳变激励极限环；
- 补偿量限幅 ±20 V，并低通（一拍）抑制噪声；
- 观测器使用**补偿后**的电压（与实际更接近）。

---

## 8. 验证方案（详见 `docs/03`）

| 级别 | 内容 | 判据 |
|---|---|---|
| L0 | 浮点模型（既有 `sim/`） | 算法可行性 |
| L1 | 定点模型 `model/obs_ref.py` | 与浮点差 ≤0.002°（已验证：0.0012°） |
| L2 | RTL vs 定点模型，黄金向量回放 | 逐拍 ≤2 LSB |
| L3 | 闭环仿真（RTL + 电机模型） | 起动/切换/升速波形与模型一致 |
| L4 | HIL（AXI 注入 i/u 序列） | 实时性、快照一致性 |
| L5 | 台架（编码器对比、切换重复性） | `docs/01 §12` 验收指标 |

黄金向量格式（CSV，每行一拍）：

```
t_us, v_alpha, v_beta, i_alpha, i_beta, theta_hat, omega_hat, e_d, e_q, emag
```

由 `model/obs_ref.py` + 闭环记录生成；RTL testbench 用 `$fscanf` 回放并逐拍比对。

---

## 9. 开发里程碑

| 阶段 | 周 | 交付物 | 验收 |
|---|---|---|---|
| M0 | W0 | 本文档 + 定点模型 + 系数头文件 | 模型可复现（`run_obs_sim.py`） |
| M1 | W1–2 | `obs_park4`、`obs_core`、`obs_pll`、`obs_angle` RTL + 单元 tb | 与模型逐拍 ≤2 LSB |
| M2 | W3 | `obs_cordic_vec` + 溢出/象限用例 | 全角度扫描误差 <0.01° |
| M3 | W4 | `obs_top` 时序编排 + 集成到 `motor_ctrl_core` | 综合通过、100 MHz 收敛 |
| M4 | W5 | 双通路 A/B（AXI 快照）+ 闭环仿真 | 软件/RTL 角度差 <2° |
| M5 | W6 | 死区补偿 + 切换参数重定时 | 450 rpm 误差 <5° |
| M6 | W7–8 | 台架 bring-up：定位→I/f→切换→升速 | `docs/01 §12` 全部通过 |

---

## 10. 风险

| 风险 | 触发条件 | 对策 |
|---|---|---|
| CORDIC 溢出 | `|ê|` > 0.607 pu | 34 位内部（§6.2） |
| 观测器与电流环相互激励 | 观测器带宽过高 | ωo 从 300 Hz 起调，PLL ≤ωo/5 |
| 切换冲击 | 预置没做 | 切换瞬间预置 θ̂/积分（§6.6） |
| 死区未补偿 | 低速误差 16° | 前馈 + 线性化（§7.3） |
| 采样延时估计错 | dec_phase 未对齐 | 用快照核验 `θ̂ − ω̂Ts/2` 的方向与大小 |
| AXI 写寄存器毛刺 | 参数在运行中修改 | 沿用现有"影子寄存器 + 谷点装载"机制 |

---

## 附录　新增寄存器（AXI4-Lite，偏移 0x130~0x16C）

| 偏移 | 名称 | 读写 | 说明 |
|---|---|---|---|
| 0x130 | `OBS_CTRL` | RW | bit0 `obs_use_angle`，bit1 `obs_int_reset`，bit2 `obs_lead_en` |
| 0x134 | `OBS_KP` | RW | PLL 比例（Q31，默认 0x6B3A_xxxx） |
| 0x138 | `OBS_KI` | RW | PLL 积分步长（Q31） |
| 0x13C | `OBS_L1` | RW | 电流误差反馈系数（Q31） |
| 0x140 | `OBS_L2` | RW | EMF 积分系数（Q31，负） |
| 0x144 | `OBS_E_MIN` | RW | PLL 门限（Q31 标幺，默认 0.06） |
| 0x148 | `OBS_TCOMP` | RW | 执行侧超前（Q0.32 相位增量/标幺 ω，默认 1.5Ts） |
| 0x14C | `OBS_STATUS` | RO | bit0 `valid`，bit1 `sat_e`，bit2 `sat_w`，bit3 `gated` |
| 0x150 | `OBS_THETA` | RO | θ̂（Q0.32） |
| 0x154 | `OBS_OMEGA` | RO | ω̂（Q1.31 标幺） |
| 0x158 | `OBS_E_D` | RO | êd（Q1.31） |
| 0x15C | `OBS_E_Q` | RO | êq（Q1.31） |
| 0x160 | `OBS_E_MAG` | RO | \|ê\|（Q1.31） |
| 0x164 | `OBS_EPS` | RO | ε（Q1.31，π 归一化） |
| 0x168 | `OBS_I_D_HAT` | RO | îd（Q1.31） |
| 0x16C | `OBS_I_Q_HAT` | RO | îq（Q1.31） |

> 参数类寄存器沿用现有约定：写入影子、`pwm_tick` 装入生效值，运行中修改不会撕裂。
