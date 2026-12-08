// -----------------------------------------------------------------------------
// spd_ladrc.v : 速度环一阶线性自抗扰（LADRC + 二阶 LESO）
//
// 被控对象（速度环）： dω/dt = b0*u + f(t)      ω: rpm, u: 电流标幺
//   b0   [ (rpm/s) / pu ]   由电机参数算：b0 = 1.5*p*psi_f*I_base*(60/2π)/J
//   f(t) 总扰动（负载、摩擦、参数误差），由 ESO 的 z2 估计
//
// 离散（前向欧拉，Ts）：
//   e_obs = y - z1
//   z1   += Ts*(z2 + b0*u + beta1*e_obs)      beta1 = 2*wo
//   z2   += Ts*(beta2*e_obs)                  beta2 = wo^2
//   u0    = wc*(r - z1)                       wc = 控制器带宽 [1/s]
//   u     = (u0 - z2)/b0 = (u0 - z2)*inv_b0
//
// 定点要点（两个坑都踩过，改前先看）：
//   1) beta2 = wo^2 ≈ 3.9e5，Q16.16 放不下（需 19 位整数）→ 传 wo，用两次乘实现；
//   2) wo^2*e_obs 本身也会溢出（e=1.8 rpm 时 4.7e10）→ 必须先乘 Ts 再乘第二个 wo：
//        q = wo*e_obs;  a = q*Ts;  dz2 = a*wo
//      每步都是 32 位量级，不会饱和。
//
// 时序：23 个状态（约 90 ns @256 MHz）；乘法用 spd_mul 两级流水，
//       FSM 统一 SET -> WAIT(2 拍) -> USE；每拍最多一个 33 位饱和加/减。
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spd_ladrc #(
    parameter signed [31:0] TS_Q31 = 32'sd85899        // 40 us，Q1.31
) (
    input  wire               clk_i,
    input  wire               rst_n_i,
    input  wire               start_i,
    input  wire signed [31:0] ref_q16_i,               // 目标转速 rpm Q16.16
    input  wire signed [31:0] fb_q16_i,                // 反馈转速 rpm Q16.16
    input  wire signed [31:0] u_prev_q16_i,            // 上一拍实际施加的电流 pu（ESO 输入）
    input  wire signed [31:0] wc_q16_i,                // 控制器带宽 1/s
    input  wire signed [31:0] wo_q16_i,                // 观测器带宽 1/s
    input  wire signed [31:0] b0_q16_i,                // (rpm/s)/pu
    input  wire signed [31:0] inv_b0_q31_i,            // pu/(rpm/s)，Q1.31
    input  wire signed [31:0] z2_lim_q16_i,            // 扰动估计限幅 rpm/s
    input  wire signed [31:0] out_lim_q16_i,           // 输出限幅 pu
    input  wire               integ_clr_i,             // 清 ESO 状态
    output reg  signed [31:0] u_q16_o,
    output reg                done_o,
    output wire               busy_o
);
`include "spd_pkg.vh"

    localparam [4:0] S_IDLE  = 5'd0;
    localparam [4:0] M1_SET  = 5'd1;    // q = wo*e_obs
    localparam [4:0] S_WAIT  = 5'd2;
    localparam [4:0] S_Q     = 5'd3;
    localparam [4:0] M2_SET  = 5'd4;    // a = q*Ts
    localparam [4:0] S_AT    = 5'd5;
    localparam [4:0] M3_SET  = 5'd6;    // dz2 = a*wo
    localparam [4:0] S_DZ2   = 5'd7;
    localparam [4:0] M4_SET  = 5'd8;    // b0*u_prev
    localparam [4:0] S_TBU   = 5'd9;
    localparam [4:0] S_SUM1  = 5'd10;   // s1a = z2 + b0u
    localparam [4:0] S_SUM2  = 5'd11;   // s1 = s1a + 2*wo*e_obs
    localparam [4:0] M5_SET  = 5'd12;   // s1*Ts
    localparam [4:0] S_DZ1   = 5'd13;
    localparam [4:0] S_Z1    = 5'd14;
    localparam [4:0] S_Z2    = 5'd15;
    localparam [4:0] S_C1    = 5'd16;   // ec = r - z1
    localparam [4:0] M6_SET  = 5'd17;   // wc*ec
    localparam [4:0] S_U0    = 5'd18;
    localparam [4:0] S_DU    = 5'd19;   // du = u0 - z2
    localparam [4:0] M7_SET  = 5'd20;   // du*inv_b0
    localparam [4:0] S_USH   = 5'd21;
    localparam [4:0] S_OUT   = 5'd22;

    reg [4:0]  st, nxt;
    reg [1:0]  wcnt;
    reg signed [31:0] z1, z2, z2n;
    reg signed [31:0] eo, t1, a1, dz2, dz1;
    reg signed [31:0] tbu, s1a, s1;
    reg signed [31:0] ec, u0, du, u_sh;
    reg signed [31:0] wc_r, wo_r, b0_r, ib0_r, z2lim_r, out_lim_r;
    reg signed [31:0] ma, mb;

    wire signed [63:0] prod;

    spd_mul u_mul (
        .clk_i (clk_i),
        .a_i   (ma),
        .b_i   (mb),
        .p_o   (prod)
    );

    wire signed [32:0] eo_w = {fb_q16_i[31], fb_q16_i} - {z1[31], z1};
    wire signed [31:0] eo_c = spd_sat64({{31{eo_w[32]}}, eo_w});
    wire signed [32:0] ec_w = {ref_q16_i[31], ref_q16_i} - {z1[31], z1};
    wire signed [31:0] ec_c = spd_sat64({{31{ec_w[32]}}, ec_w});
    wire signed [31:0] p1   = spd_add(t1, t1);         // beta1*e_obs = 2*wo*e_obs

    assign busy_o = (st != S_IDLE);

    always @(posedge clk_i or negedge rst_n_i) begin
        if (!rst_n_i) begin
            st <= S_IDLE; nxt <= S_IDLE; wcnt <= 2'd0;
            z1 <= 32'sd0; z2 <= 32'sd0; z2n <= 32'sd0;
            eo <= 32'sd0; t1 <= 32'sd0; a1 <= 32'sd0;
            dz2 <= 32'sd0; dz1 <= 32'sd0;
            tbu <= 32'sd0; s1a <= 32'sd0; s1 <= 32'sd0;
            ec <= 32'sd0; u0 <= 32'sd0; du <= 32'sd0; u_sh <= 32'sd0;
            wc_r <= 32'sd0; wo_r <= 32'sd0; b0_r <= 32'sd0;
            ib0_r <= 32'sd0; z2lim_r <= 32'sd0; out_lim_r <= 32'sd0;
            ma <= 32'sd0; mb <= 32'sd0;
            u_q16_o <= 32'sd0;
            done_o  <= 1'b0;
        end else begin
            done_o <= 1'b0;
            case (st)
                S_IDLE: begin
                    if (start_i) begin
                        wc_r      <= wc_q16_i;
                        wo_r      <= wo_q16_i;
                        b0_r      <= b0_q16_i;
                        ib0_r     <= inv_b0_q31_i;
                        z2lim_r   <= z2_lim_q16_i;
                        out_lim_r <= out_lim_q16_i;
                        eo        <= eo_c;
                        if (integ_clr_i) begin
                            z1 <= 32'sd0;
                            z2 <= 32'sd0;
                        end
                        st <= M1_SET;
                    end
                end
                // ---- q = wo*e_obs ----
                M1_SET: begin
                    ma <= eo; mb <= wo_r;
                    nxt <= S_Q; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_WAIT: begin
                    if (wcnt == 2'd0) st <= nxt;
                    else              wcnt <= wcnt - 2'd1;
                end
                S_Q: begin
                    t1 <= spd_sat64(prod >>> 16);
                    st <= M2_SET;
                end
                // ---- a = q*Ts ----
                M2_SET: begin
                    ma <= t1; mb <= TS_Q31;
                    nxt <= S_AT; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_AT: begin
                    a1 <= spd_sat64(prod >>> 31);
                    st <= M3_SET;
                end
                // ---- dz2 = a*wo ----
                M3_SET: begin
                    ma <= a1; mb <= wo_r;
                    nxt <= S_DZ2; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_DZ2: begin
                    dz2 <= spd_sat64(prod >>> 16);
                    st  <= M4_SET;
                end
                // ---- b0*u_prev ----
                M4_SET: begin
                    ma <= u_prev_q16_i; mb <= b0_r;
                    nxt <= S_TBU; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_TBU: begin
                    tbu <= spd_sat64(prod >>> 16);
                    st  <= S_SUM1;
                end
                S_SUM1: begin
                    s1a <= spd_add(z2, tbu);
                    st  <= S_SUM2;
                end
                S_SUM2: begin
                    s1 <= spd_add(s1a, p1);
                    st <= M5_SET;
                end
                // ---- dz1 = Ts*s1 ----
                M5_SET: begin
                    ma <= s1; mb <= TS_Q31;
                    nxt <= S_DZ1; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_DZ1: begin
                    dz1 <= spd_sat64(prod >>> 31);
                    st  <= S_Z1;
                end
                S_Z1: begin
                    z1  <= spd_add(z1, dz1);
                    z2n <= spd_add(z2, dz2);
                    st  <= S_Z2;
                end
                S_Z2: begin
                    z2 <= spd_clamp(z2n, z2lim_r);
                    st <= S_C1;
                end
                // ---- ec = r - z1 ----
                S_C1: begin
                    ec <= ec_c;
                    st <= M6_SET;
                end
                // ---- u0 = wc*ec ----
                M6_SET: begin
                    ma <= ec; mb <= wc_r;
                    nxt <= S_U0; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_U0: begin
                    u0 <= spd_sat64(prod >>> 16);
                    st <= S_DU;
                end
                S_DU: begin
                    du <= spd_add(u0, -z2);
                    st <= M7_SET;
                end
                // ---- u = du*inv_b0 ----
                M7_SET: begin
                    ma <= du; mb <= ib0_r;
                    nxt <= S_USH; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_USH: begin
                    u_sh <= spd_sat64(prod >>> 31);
                    st   <= S_OUT;
                end
                S_OUT: begin
                    u_q16_o <= spd_clamp(u_sh, out_lim_r);
                    done_o  <= 1'b1;
                    st      <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
