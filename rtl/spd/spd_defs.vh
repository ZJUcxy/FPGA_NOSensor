// -----------------------------------------------------------------------------
// spd_defs.vh : 速度环默认参数（300 V / 25 A，p=4，J=0.01 kg·m^2，ψf=0.105 Wb）
//
// 这些值只是"可直接跑起来"的起点，实机必须按辨识结果重算（见 docs/04 §5）：
//   kp = Kp_A[ A/(rad/s) ] / 9.5493 / I_base
//   ki = Ki_A[ A/(rad/s)/s ] / 9.5493 / I_base
//   b0 = 1.5*p*psi_f*I_base*9.5493 / J           [ (rpm/s) / pu ]
//   inv_b0 = 2^31 / b0
//
// 注意：本文件按"模块内 include"使用（localparam 是模块作用域），不要加 include
// guard，否则同一编译单元里后续模块会因宏已定义而拿不到常量。
// -----------------------------------------------------------------------------

// ---- PI ----
localparam signed [31:0] SPD_KP_Q16     = 32'sd686;         // 0.01047 pu/rpm   (=2.5 A/(rad/s))
localparam signed [31:0] SPD_KI_Q16     = 32'sd32942;       // 0.5026  pu/(rpm*s) (=120 A/(rad/s)/s)
localparam signed [31:0] SPD_INTLIM_Q16 = 32'sd98304;       // ±1.5 pu 积分限幅

// ---- LADRC ----
localparam signed [31:0] SPD_WC_Q16     = 32'sd8235496;     // 2*pi*20  rad/s 控制器带宽
localparam signed [31:0] SPD_WO_Q16     = 32'd41177481;     // 2*pi*100 rad/s 观测器带宽
localparam signed [31:0] SPD_B0_Q16     = 32'sd985661440;   // 15040 (rpm/s)/pu
localparam signed [31:0] SPD_IB0_Q31    = 32'sd142784;      // 2^31/15040
localparam signed [31:0] SPD_Z2LIM_Q16  = 32'sd985661440;   // ±15040 rpm/s = 1*b0

// ---- 公共 ----
localparam signed [31:0] SPD_OUTLIM_Q16 = 32'sd65536;       // ±1.0 pu 输出限幅
localparam signed [31:0] SPD_TS_Q31     = 32'sd85899;       // 40 us
