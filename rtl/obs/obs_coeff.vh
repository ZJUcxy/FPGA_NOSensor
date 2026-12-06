// -----------------------------------------------------------------------------
// obs_coeff.vh : 无感观测器定点系数（自动生成，勿手改）
// 生成脚本: python model/obs_ref.py --emit
// 生成参数: Rs=0.18 ohm, Ls=1.0 mH, psi_f=0.105 Wb, Vdc=300.0 V, p=4
//           I_b=25.0 A, U_b=173.205081 V, w_b=2*pi*600 rad/s
//           Ts=40.0 us (25 kHz), wo=2*pi*400 rad/s, wn=2*pi*80 rad/s
// 约定: 所有量为 Q1.31 标幺; 角度为 Q0.32 相位; 乘法用 >>>31 后饱和
// -----------------------------------------------------------------------------
`ifndef OBS_COEFF_VH
`define OBS_COEFF_VH

// v -> di: Ts*U_b/(Ls*I_b)          = 0.277128129
localparam signed [31:0] OBS_A_V     = 32'sd595128126;
// i -> di: Ts*Rs/Ls                 = 0.007200000
localparam signed [31:0] OBS_A_R     = 32'sd15461882;
// w -> 交叉耦合: Ts*w_b             = 0.150796447
localparam signed [31:0] OBS_A_W     = 32'sd323832905;
// 电流误差反馈: Ts*L1               = 0.193861930
localparam signed [31:0] OBS_A_L1    = 32'sd416315324;
// 电流误差 -> e: Ts*L2*I_b/U_b      = -0.036468600
localparam signed [31:0] OBS_A_L2    = -32'sd78315722;
// PLL 比例: 2*zeta*wn*pi/w_b        = 0.837758041
localparam signed [31:0] OBS_KP      = 32'sd1799071694;
// PLL 积分步长: wn^2*Ts*pi/w_b      = 0.008422062
localparam signed [31:0] OBS_KI      = 32'sd18086241;
// w -> 角度增量: Ts*w_b/pi（Q0.32 相位 LSB / 标幺 w / 拍）
localparam signed [31:0] OBS_A_THETA = 32'sd103079215;
// PLL 起作用的 e 门限（标幺，10 V）
localparam signed [31:0] OBS_E_MIN   = 32'sd128849019;
// 角速度限幅（标幺，0.5 = 3000 rpm @p=4）
localparam signed [31:0] OBS_W_MAX   = 32'sd1073741824;
// 执行侧角度超前（Q0.32 相位 LSB，按标幺 w 计）
localparam signed [31:0] OBS_LEAD    = 32'sd154618823;
// 测量侧角度滞后（Q0.32 相位 LSB，按标幺 w 计）
localparam signed [31:0] OBS_LAG     = 32'sd51539608;

`endif // OBS_COEFF_VH
