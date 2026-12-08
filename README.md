# FPGA_NOSensor — 基于 Kintex-7 的表贴式 PMSM 无位置传感器控制

> 目标：在 `xc7k325tffg900-2` 上，把**表贴式 PMSM 的无感控制**从"软件联合调试"推进到
> **观测器全硬件实时运行**（25 kHz），并与已实现的 FOC / I/f 起动共用同一套 100 MHz 控制时基。

---

## 1. 项目定位

| 项目 | 内容 |
|---|---|
| 器件 | Xilinx Kintex-7 `xc7k325tffg900-2`，Vivado 2022.2 |
| 控制时基 | 100 MHz（10 ns），PWM 25 kHz（4000 计数三角载波），电流采样 25 kHz |
| 电流采样 | 3 × AMC1306（ΔΣ 隔离），19.2 MHz MCK，FPGA 内 sinc3（OSR=256）+ 三相捕获 |
| 已有能力 | Clark/Park、CORDIC、电流环 PI、矢量限幅、SVPWM/死区、保护、AXI 寄存器、I/f 起动与无扰切换 |
| 本期目标 | 估计 dq 系 EEMF 观测器 + 归一化 PLL，25 kHz 全流水定点实现，替换软件下发的角度/转速 |
| 电机 | 300 V / 25 A 表贴式 PMSM，p=4，Rs=0.18 Ω，Ls=1.0 mH，ψf=0.105 Wb（示例值，待辨识） |

## 2. 文档

| 文档 | 内容 | 状态 |
|---|---|---|
| [01 无感控制技术方案](docs/01_无感控制技术方案.md) | 数学模型、可观测性、算法综述与选型、观测器/PLL 设计、延时链、起动切换、性能预测、风险与验收 | 初稿 |
| [02 FPGA 实现方案](docs/02_FPGA实现方案.md) | 架构、模块划分、定点格式、时序预算、与现有 FOC 的集成、寄存器扩展、资源估算、开发计划 | 初稿 |
| [03 验证与标定计划](docs/03_验证与标定计划.md) | 三级验证（浮点/定点/RTL）、xsim 用例、台架步骤、标定顺序、验收指标 | 初稿 |
| [04 速度环设计](docs/04_速度环设计.md) | PI / LADRC 结构、定点约定、参数计算、抗饱和、仿真与 256 MHz 时序结果 | 已验证 |

> Word 版（01+02 合并，供评审/打印）：[无感控制技术方案_Kintex7.docx](docs/无感控制技术方案_Kintex7.docx)，
> 由 `python docs/build_docx.py` 从上述 Markdown 生成，改文档请改 Markdown。

## 3. 代码

```
model/
  obs_ref.py        # 定点参考模型（Q1.31 标幺）+ 系数生成（--emit）
  run_obs_sim.py    # PMSM + 25 kHz 电流环 + 观测器闭环验证，出图与指标表
  results/          # 仿真日志与图
docs/               # 方案文档
rtl/obs/            # 观测器 RTL（本期落地目标，obs_coeff.vh 由模型生成）
rtl/spd/            # 速度环 RTL：spd_pi / spd_ladrc / speed_ctrl + 默认参数
sim/tb_speed_ctrl.v # 速度环自检 testbench（xsim）
scripts/            # 仿真与 256 MHz 时序验证脚本
constraints/        # 时序约束（spd_timing.xdc）
```

### 快速开始

```bash
# 观测器定点系数 / 闭环验证
python model/obs_ref.py --emit
python model/run_obs_sim.py

# 速度环功能仿真（xsim）
xvlog -i rtl/spd rtl/spd/spd_mul.v rtl/spd/spd_pi.v rtl/spd/spd_ladrc.v rtl/spd/speed_ctrl.v sim/tb_speed_ctrl.v
xelab tb_speed_ctrl -s tb_sim
xsim tb_sim -R

# 速度环 256 MHz 时序（Vivado 2022.2，WNS >= 0 通过）
vivado -mode batch -source scripts/synth_speed_ctrl.tcl
```

## 4. 与既有工作的关系

本仓库是 `FPGA_NOSensor` 新仓库，承接以下既有资产（在各自仓库中已提交、已仿真/综合）：

| 资产 | 位置 | 本仓库用法 |
|---|---|---|
| FOC/电流环/I/f 起动 RTL（18 个模块） | 本地工作区 `nosensor/rtl`（分支 `cursor-FPGA`，提交 `0f2d816`） | 作为基线，观测器接入其 `motor_ctrl_core` 的 SENS 通路 |
| 5 kHz DSP 无感方案（EEMF + PLL、I/f、切换、仿真） | 本地工作区 `无感算法方案/` | 算法来源与指标基线（`docs/01` 引用其结论） |
| AMC1306 群延时与补偿分析 | `无感算法方案/amc1306/` | 决定采样侧角度滞后（`docs/01 §5`） |

> 说明：基线 RTL 尚未复制进本仓库。本期交付为**方案文档 + 定点参考模型 + 系数生成**；
> RTL 落地按 `docs/02 §9` 的里程碑推进（先 `obs_core` 单元级，再接入 `motor_ctrl_core`）。

## 5. 当前结论（一句话）

25 kHz、Ls=1 mH 的条件下，**传统 SMO 的滑模抖振（≈5.3 A/拍）仍不可接受**，采用
**估计 dq 系 EEMF 观测器 + 归一化 PLL（CORDIC 鉴相）**；仿真中（含 2 µs 死区、0.03 A 噪声）
1500 rpm 角度误差 7.0°、3000 rpm 3.4°，误差主因是**未补偿的逆变器死区**而非观测器本身。
