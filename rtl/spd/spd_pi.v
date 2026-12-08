// -----------------------------------------------------------------------------
// spd_pi.v : 速度环 PI 调节器（输出/积分双限幅 + 条件积分抗饱和）
//
// 单位：速度 rpm Q16.16；输出电流 Q16.16 标幺（1.0 = I_base）
// 时序：每个 start_i 约 22 拍。25 kHz 周期 10240 拍，余量 >99%。
//
// 256 MHz 收敛做法：
//   * 32x32 乘法交给 spd_mul（4 级流水），FSM 用 SET -> WAIT(4 拍) -> USE 取结果；
//   * 每拍最多一个 33 位饱和加/减；
//   * integ_clr_i 在 start 当拍锁存，单周期清除脉冲不会丢。
//
// 抗饱和：输出限幅 + 积分限幅 + 条件积分（输出饱和且误差同向时冻结积分）
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spd_pi #(
    parameter signed [31:0] TS_Q31 = 32'sd85899        // 40 us，Q1.31
) (
    input  wire               clk_i,
    input  wire               rst_n_i,
    input  wire               start_i,                 // 单拍启动
    input  wire signed [31:0] ref_q16_i,               // 目标转速 rpm Q16.16
    input  wire signed [31:0] fb_q16_i,                // 反馈转速 rpm Q16.16
    input  wire signed [31:0] kp_q16_i,                // pu/rpm
    input  wire signed [31:0] ki_q16_i,                // pu/(rpm*s)
    input  wire signed [31:0] out_lim_q16_i,           // 输出限幅 pu
    input  wire signed [31:0] int_lim_q16_i,           // 积分限幅 pu
    input  wire               integ_clr_i,             // 清积分（高有效）
    output reg  signed [31:0] u_q16_o,                 // 电流给定 pu Q16.16
    output reg                done_o,                  // 单拍完成
    output wire               busy_o
);
`include "spd_pkg.vh"

    localparam [3:0] S_IDLE   = 4'd0;
    localparam [3:0] S_P_SET  = 4'd1;
    localparam [3:0] S_WAIT   = 4'd2;
    localparam [3:0] S_P      = 4'd3;
    localparam [3:0] S_I_SET  = 4'd4;
    localparam [3:0] S_I      = 4'd5;
    localparam [3:0] S_TS_SET = 4'd6;
    localparam [3:0] S_DI     = 4'd7;
    localparam [3:0] S_A      = 4'd8;
    localparam [3:0] S_B      = 4'd9;
    localparam [3:0] S_C      = 4'd10;

    reg [3:0]  st, nxt;
    reg [1:0]  wcnt;
    reg signed [31:0] e, p, t1, integ;
    reg signed [31:0] u_sum, integ_sum;
    reg               hold;
    reg signed [31:0] kp_r, ki_r, out_lim_r, int_lim_r;
    reg signed [31:0] ma, mb;
    reg signed [31:0] di;
    reg               clr_r;

    wire signed [63:0] prod;

    spd_mul u_mul (
        .clk_i (clk_i),
        .a_i   (ma),
        .b_i   (mb),
        .p_o   (prod)
    );

    wire signed [32:0] e_w = {ref_q16_i[31], ref_q16_i} - {fb_q16_i[31], fb_q16_i};
    wire signed [31:0] e_c = spd_sat64({{31{e_w[32]}}, e_w});

    assign busy_o = (st != S_IDLE);

    always @(posedge clk_i or negedge rst_n_i) begin
        if (!rst_n_i) begin
            st        <= S_IDLE;
            nxt       <= S_IDLE;
            wcnt      <= 2'd0;
            e         <= 32'sd0;
            p         <= 32'sd0;
            t1        <= 32'sd0;
            integ     <= 32'sd0;
            u_sum     <= 32'sd0;
            integ_sum <= 32'sd0;
            hold      <= 1'b0;
            kp_r      <= 32'sd0;
            ki_r      <= 32'sd0;
            out_lim_r <= 32'sd0;
            int_lim_r <= 32'sd0;
            ma        <= 32'sd0;
            mb        <= 32'sd0;
            di        <= 32'sd0;
            clr_r     <= 1'b0;
            u_q16_o   <= 32'sd0;
            done_o    <= 1'b0;
        end else begin
            done_o <= 1'b0;
            case (st)
                S_IDLE: begin
                    if (start_i) begin
                        kp_r      <= kp_q16_i;
                        ki_r      <= ki_q16_i;
                        out_lim_r <= out_lim_q16_i;
                        int_lim_r <= int_lim_q16_i;
                        e         <= e_c;
                        clr_r     <= integ_clr_i;
                        st        <= S_P_SET;
                    end
                end
                // ---- p = e*kp ----
                S_P_SET: begin
                    ma <= e; mb <= kp_r;
                    nxt <= S_P; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_WAIT: begin
                    if (wcnt == 2'd0) st <= nxt;
                    else              wcnt <= wcnt - 2'd1;
                end
                S_P: begin
                    p  <= spd_sat64(prod >>> 16);
                    st <= S_I_SET;
                end
                // ---- t1 = e*ki ----
                S_I_SET: begin
                    ma <= e; mb <= ki_r;
                    nxt <= S_I; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_I: begin
                    t1 <= spd_sat64(prod >>> 16);
                    st <= S_TS_SET;
                end
                // ---- di = t1*Ts ----
                S_TS_SET: begin
                    ma <= t1; mb <= TS_Q31;
                    nxt <= S_DI; wcnt <= 2'd3; st <= S_WAIT;
                end
                S_DI: begin
                    di <= spd_sat64(prod >>> 31);
                    st <= S_A;
                end
                // ---- 输出与积分 ----
                S_A: begin
                    u_sum <= spd_add(p, integ);
                    st    <= S_B;
                end
                S_B: begin
                    integ_sum <= spd_add(integ, di);
                    u_q16_o   <= clr_r ? spd_clamp(p, out_lim_r)
                                             : spd_clamp(u_sum, out_lim_r);
                    hold      <= spd_push_out(u_sum, out_lim_r, e);
                    st        <= S_C;
                end
                S_C: begin
                    integ  <= clr_r ? 32'sd0
                            : spd_clamp(hold ? integ : integ_sum, int_lim_r);
                    done_o <= 1'b1;
                    st     <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
