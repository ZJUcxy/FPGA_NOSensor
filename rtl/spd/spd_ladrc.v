// -----------------------------------------------------------------------------
// spd_ladrc.v : 速度环一阶线性自抗扰（LADRC + 二阶 LESO）
//
// 被控对象： dω/dt = b0*u + f(t)     ω: rpm, u: 电流标幺
//   b0  [ (rpm/s) / pu ] = 1.5*p*ψf*I_base*(60/(2π))/J
//   f   总扰动，由 ESO 的 z2 估计
//
// 离散（前向欧拉）：
//   e_obs = y - z1
//   z1   += Ts*(z2 + b0*u + 2*wo*e_obs)
//   z2   += Ts*(wo^2*e_obs)
//   u     = (wc*(r - z1) - z2) * inv_b0
//
// 定点顺序（Q16.16 直接算 wo*e 或 wc*e 会在 |e|≳50 rpm 时饱和）：
//   wTs = wo*Ts                         // ~0.025，Q16.16 约 1647
//   q   = wTs*e_obs                     // = Ts*wo*e，1000 rpm 误差时约 25 rpm
//   dz2 = q*wo
//   dz1 = Ts*z2 + Ts*(b0*u) + 2*q
//   ue  = (wc*inv_b0)*(r-z1)            // 先把 wc/b0 收成 pu/rpm，再乘误差
//   uz  = z2*inv_b0
//   u   = clamp(ue - uz)
//
// 控制律使用本拍更新后的 z1/z2。integ_clr_i 在 start 当拍生效：
// 状态与 e_obs、u_prev 都按 0 处理，本拍只输出 wc*r/b0。
//
// 时序：9 次 32x32 乘法，每次 SET -> WAIT(4) -> USE；每拍最多一个 33 位加/减。
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spd_ladrc #(
    parameter signed [31:0] TS_Q31 = 32'sd85899
) (
    input  wire               clk_i,
    input  wire               rst_n_i,
    input  wire               start_i,
    input  wire signed [31:0] ref_q16_i,
    input  wire signed [31:0] fb_q16_i,
    input  wire signed [31:0] u_prev_q16_i,
    input  wire signed [31:0] wc_q16_i,
    input  wire signed [31:0] wo_q16_i,
    input  wire signed [31:0] b0_q16_i,
    input  wire signed [31:0] inv_b0_q31_i,
    input  wire signed [31:0] z2_lim_q16_i,
    input  wire signed [31:0] out_lim_q16_i,
    input  wire               integ_clr_i,
    output reg  signed [31:0] u_q16_o,
    output reg                done_o,
    output wire               busy_o
);
`include "spd_pkg.vh"

    localparam [4:0] S_IDLE = 5'd0;
    localparam [4:0] S_WAIT = 5'd1;
    localparam [4:0] M_WOTS = 5'd2;
    localparam [4:0] S_WOTS = 5'd3;
    localparam [4:0] M_Q    = 5'd4;
    localparam [4:0] S_Q    = 5'd5;
    localparam [4:0] M_DZ2  = 5'd6;
    localparam [4:0] S_DZ2  = 5'd7;
    localparam [4:0] M_BU   = 5'd8;
    localparam [4:0] S_BU   = 5'd9;
    localparam [4:0] M_TZ   = 5'd10;
    localparam [4:0] S_TZ   = 5'd11;
    localparam [4:0] M_TB   = 5'd12;
    localparam [4:0] S_TB   = 5'd13;
    localparam [4:0] S_A1   = 5'd14;
    localparam [4:0] S_A2   = 5'd15;
    localparam [4:0] S_A3   = 5'd16;
    localparam [4:0] S_Z1   = 5'd17;
    localparam [4:0] S_Z2   = 5'd18;
    localparam [4:0] S_EC   = 5'd19;
    localparam [4:0] M_WCIB = 5'd20;
    localparam [4:0] S_WCIB = 5'd21;
    localparam [4:0] M_UE   = 5'd22;
    localparam [4:0] S_UE   = 5'd23;
    localparam [4:0] M_UZ   = 5'd24;
    localparam [4:0] S_UZ   = 5'd25;
    localparam [4:0] S_SUB  = 5'd26;
    localparam [4:0] S_OUT  = 5'd27;

    reg [4:0]  st, nxt;
    reg [1:0]  wcnt;
    reg signed [31:0] z1, z2, z2n;
    reg signed [31:0] eo, wots, q, dz2, dz1, qq, acc;
    reg signed [31:0] b0u, tz, tb;
    reg signed [31:0] ec, wcib, ue, uz, u_raw;
    reg signed [31:0] ref_r, up_r;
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

    assign busy_o = (st != S_IDLE);

    task mul_go;
        input signed [31:0] a;
        input signed [31:0] b;
        input [4:0]         dest;
        begin
            ma   <= a;
            mb   <= b;
            nxt  <= dest;
            wcnt <= 2'd3;
            st   <= S_WAIT;
        end
    endtask

    always @(posedge clk_i or negedge rst_n_i) begin
        if (!rst_n_i) begin
            st <= S_IDLE; nxt <= S_IDLE; wcnt <= 2'd0;
            z1 <= 32'sd0; z2 <= 32'sd0; z2n <= 32'sd0;
            eo <= 32'sd0; wots <= 32'sd0; q <= 32'sd0;
            dz2 <= 32'sd0; dz1 <= 32'sd0; qq <= 32'sd0; acc <= 32'sd0;
            b0u <= 32'sd0; tz <= 32'sd0; tb <= 32'sd0;
            ec <= 32'sd0; wcib <= 32'sd0; ue <= 32'sd0; uz <= 32'sd0; u_raw <= 32'sd0;
            ref_r <= 32'sd0; up_r <= 32'sd0;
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
                        ref_r     <= ref_q16_i;
                        if (integ_clr_i) begin
                            z1   <= 32'sd0;
                            z2   <= 32'sd0;
                            eo   <= 32'sd0;
                            up_r <= 32'sd0;
                        end else begin
                            eo   <= eo_c;
                            up_r <= u_prev_q16_i;
                        end
                        st <= M_WOTS;
                    end
                end
                S_WAIT: begin
                    if (wcnt == 2'd0) st <= nxt;
                    else              wcnt <= wcnt - 2'd1;
                end
                // wTs = wo*Ts
                M_WOTS: mul_go(wo_r, TS_Q31, S_WOTS);
                S_WOTS: begin
                    wots <= spd_sat64(prod >>> 31);
                    st   <= M_Q;
                end
                // q = wTs*e_obs
                M_Q: mul_go(wots, eo, S_Q);
                S_Q: begin
                    q  <= spd_sat64(prod >>> 16);
                    st <= M_DZ2;
                end
                // dz2 = q*wo
                M_DZ2: mul_go(q, wo_r, S_DZ2);
                S_DZ2: begin
                    dz2 <= spd_sat64(prod >>> 16);
                    st  <= M_BU;
                end
                // b0*u_prev
                M_BU: mul_go(up_r, b0_r, S_BU);
                S_BU: begin
                    b0u <= spd_sat64(prod >>> 16);
                    st  <= M_TZ;
                end
                // Ts*z2
                M_TZ: mul_go(z2, TS_Q31, S_TZ);
                S_TZ: begin
                    tz <= spd_sat64(prod >>> 31);
                    st <= M_TB;
                end
                // Ts*(b0*u)
                M_TB: mul_go(b0u, TS_Q31, S_TB);
                S_TB: begin
                    tb <= spd_sat64(prod >>> 31);
                    st <= S_A1;
                end
                S_A1: begin
                    qq <= spd_add(q, q);
                    st <= S_A2;
                end
                S_A2: begin
                    acc <= spd_add(tz, tb);
                    st  <= S_A3;
                end
                S_A3: begin
                    dz1 <= spd_add(qq, acc);
                    st  <= S_Z1;
                end
                S_Z1: begin
                    z1  <= spd_add(z1, dz1);
                    z2n <= spd_add(z2, dz2);
                    st  <= S_Z2;
                end
                S_Z2: begin
                    z2 <= spd_clamp(z2n, z2lim_r);
                    st <= S_EC;
                end
                S_EC: begin
                    ec <= spd_sub(ref_r, z1);
                    st <= M_WCIB;
                end
                // wc/b0 ，Q16.16 pu/rpm
                M_WCIB: mul_go(wc_r, ib0_r, S_WCIB);
                S_WCIB: begin
                    wcib <= spd_sat64(prod >>> 31);
                    st   <= M_UE;
                end
                M_UE: mul_go(wcib, ec, S_UE);
                S_UE: begin
                    ue <= spd_sat64(prod >>> 16);
                    st <= M_UZ;
                end
                M_UZ: mul_go(z2, ib0_r, S_UZ);
                S_UZ: begin
                    uz <= spd_sat64(prod >>> 31);
                    st <= S_SUB;
                end
                // 减法和限幅拆开，避免 33 位减法再接比较器超出 3.906 ns
                S_SUB: begin
                    u_raw <= spd_sub(ue, uz);
                    st    <= S_OUT;
                end
                S_OUT: begin
                    u_q16_o <= spd_clamp(u_raw, out_lim_r);
                    done_o  <= 1'b1;
                    st      <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
